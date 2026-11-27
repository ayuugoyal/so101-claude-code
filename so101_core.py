"""Thread-safe control of the SO-101 follower arm, used by the MCP server (and usable from any Python app).

Safety model:
  * every target is clamped to the joint's calibrated range (LeRobot does not clamp in degrees mode),
  * motion is interpolated with a speed cap, and LeRobot's max_relative_target clamps every step,
  * stop() halts any motion or teleop at the next step and the arm holds where it is,
  * before torque is ever released the arm goes back to its rest pose, so it never drops,
  * an optional idle timer parks and releases the arm when no command arrives for a while.
Nothing here prints to stdout (the MCP server uses stdout as its channel); logs go to the logging module.
"""

import json
import logging
import threading
import time
from collections import deque
from pathlib import Path

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

log = logging.getLogger("so101")
logging.getLogger("lerobot.robots.utils").setLevel(logging.ERROR)  # per-step clamp notices are expected

FPS = 30
DEFAULT_SPEED = 40.0  # deg/s for the joint that travels furthest
MAX_SPEED = 100.0
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
RAISED = {"shoulder_lift": 0.0, "elbow_flex": -40.0, "wrist_flex": 0.0}
GESTURES = ["wave", "nod", "shake", "look_around", "garba"]


class Cancelled(Exception):
    """Raised inside a motion when stop() was requested."""


class Arm:
    def __init__(self, port="COM13", robot_id="my_follower", poses_file: Path | None = None, idle_release_s=0.0):
        self.port, self.robot_id = port, robot_id
        self.poses_file = poses_file or Path(__file__).parent / "poses.json"
        self.idle_release_s = idle_release_s
        self.limits: dict[str, tuple[float, float]] = {}
        self._robot: SO101Follower | None = None
        self._lock = threading.RLock()  # one command on the bus at a time
        self._cancel = threading.Event()
        self._idle_timer: threading.Timer | None = None
        self._teleop_thread: threading.Thread | None = None
        self._teleop_stop = threading.Event()
        self.stop_count = 0  # bumped by stop(), so multi-step sequences can tell they were interrupted
        self.port_blocked = lambda port: False  # an app can swap this in while something else uses the port
        self.state = {
            "connected": False, "mode": "idle", "joints": {}, "temps": {}, "voltage": None,
            "teleop": False, "last_result": "", "last_error": "",
        }
        self.events: deque = deque(maxlen=40)

    # ------------------------------------------------------------ connection
    @property
    def connected(self) -> bool:
        return self._robot is not None

    def connect(self) -> SO101Follower:
        with self._lock:
            if self._robot is None:
                from serial.tools import list_ports

                if self.port_blocked(self.port):
                    raise RuntimeError(f"{self.port} is in use by another tool. Finish or cancel it first.")
                if self.port not in {p.device for p in list_ports.comports()}:
                    raise RuntimeError(f"Follower board not found on {self.port}. Is its USB cable plugged in? "
                                       "(If it moved, set SO101_PORT; lerobot-find-port lists ports.)")
                robot = SO101Follower(SO101FollowerConfig(port=self.port, id=self.robot_id, max_relative_target=15.0))
                try:
                    robot.connect(calibrate=False)
                except PermissionError as e:
                    raise RuntimeError(f"{self.port} is busy: another program (teleop, LeLab, a script) has it open. "
                                       "Close it and try again.") from e
                except Exception as e:
                    if "denied" in str(e).lower():
                        raise RuntimeError(f"{self.port} is busy: another program has it open. Close it and try again.") from e
                    raise RuntimeError(f"The board on {self.port} is plugged in but the motors don't answer. "
                                       f"Is the follower's 12V power adapter on? ({type(e).__name__}: {e})") from e
                if not robot.is_calibrated:
                    robot.disconnect()
                    raise RuntimeError(f"This computer has no LeRobot calibration for '{self.robot_id}'. Run lerobot-calibrate "
                                       "for the follower with this id, or set SO101_ID to the id you used.")
                for name, cal in robot.calibration.items():
                    if name == "gripper":
                        self.limits[name] = (0.0, 100.0)
                    else:
                        mid = (cal.range_min + cal.range_max) / 2
                        self.limits[name] = ((cal.range_min - mid) * 360 / 4095, (cal.range_max - mid) * 360 / 4095)
                self._robot = robot
                self.state["connected"] = True
                self.note(f"Connected to {self.robot_id} on {self.port}")
            return self._robot

    def park_and_release(self) -> str:
        self.stop_teleop()
        with self._lock:
            if self._robot is None:
                return "Arm is not connected; nothing to release."
            self._cancel.clear()
            rest = self.load_poses().get("rest")
            self.state["mode"] = "parking"
            try:
                if rest:
                    self._move(rest, 35)
                    time.sleep(0.4)
            finally:
                self._robot.disconnect()  # disables torque
                self._robot = None
                self.state.update(connected=False, mode="idle")
            return self.note("Parked at rest and released (torque off).")

    # ------------------------------------------------------------ state
    def note(self, msg: str) -> str:
        self.events.append((time.time(), msg))
        self.state["last_result"] = msg
        log.info(msg)
        return msg

    def present(self) -> dict[str, float]:
        with self._lock:
            obs = self.connect().get_observation()
            joints = {k.removesuffix(".pos"): float(v) for k, v in obs.items() if k.endswith(".pos")}
            self.state["joints"] = joints
            return joints

    def read_health(self) -> None:
        with self._lock:
            bus = self.connect().bus
            self.state["temps"] = bus.sync_read("Present_Temperature", normalize=False)
            volts = bus.sync_read("Present_Voltage", normalize=False)
            self.state["voltage"] = round(sum(volts.values()) / len(volts) / 10, 1)

    def poll(self) -> None:
        """Refresh joint readings if the bus is free (for a UI's background poller)."""
        if self._robot is None or self.state["teleop"]:
            return
        if self._lock.acquire(blocking=False):
            try:
                self.present()
            except Exception as e:  # noqa: BLE001
                self.state["last_error"] = f"read failed: {e}"
            finally:
                self._lock.release()

    def status_text(self) -> str:
        with self._lock:
            pose = self.present()
            self.read_health()
            lines = [f"Connected: {self.robot_id} on {self.port}. Torque on (holding position)."]
            for k in JOINTS:
                lo, hi = self.limits[k]
                lines.append(f"  {k:<14} {pose[k]:7.1f}   range [{lo:.0f}, {hi:.0f}]   {self.state['temps'].get(k, '?')}°C")
            lines.append(f"Supply: {self.state['voltage']} V")
            lines.append(f"Saved poses: {', '.join(self.load_poses()) or 'none'}")
            return "\n".join(lines)

    # ------------------------------------------------------------ poses
    def load_poses(self) -> dict[str, dict[str, float]]:
        return json.loads(self.poses_file.read_text(encoding="utf-8")) if self.poses_file.exists() else {}

    def save_pose(self, name: str) -> str:
        with self._lock:
            poses = self.load_poses()
            poses[name] = {k: round(v, 1) for k, v in self.present().items()}
            self.poses_file.write_text(json.dumps(poses, indent=2), encoding="utf-8")
            return self.note(f"Saved pose '{name}': {fmt(poses[name])}")

    # ------------------------------------------------------------ motion
    def clamp(self, targets: dict[str, float]) -> tuple[dict[str, float], list[str]]:
        self.connect()  # limits come from the calibration, loaded on connect
        out, notes = {}, []
        for name, value in targets.items():
            if name not in JOINTS:
                raise ValueError(f"Unknown joint '{name}'. Joints: {', '.join(JOINTS)}")
            lo, hi = self.limits[name]
            clamped = min(max(float(value), lo), hi)
            if abs(clamped - value) > 0.05:
                notes.append(f"{name} {value:.1f} -> {clamped:.1f} (limit)")
            out[name] = clamped
        return out, notes

    def _move(self, targets: dict[str, float], speed: float) -> list[str]:
        """Ease the given joints to targets (others hold). Caller holds the lock."""
        targets, notes = self.clamp(targets)
        speed = min(max(speed, 5.0), MAX_SPEED)
        start = self.present()
        goal = {**start, **targets}
        dist = max(abs(goal[k] - start[k]) for k in goal)
        steps = max(1, round(dist / speed * FPS))
        for i in range(1, steps + 1):
            if self._cancel.is_set():
                raise Cancelled()
            a = i / steps
            a = a * a * (3 - 2 * a)  # smoothstep: gentle start and stop
            cmd = {k: start[k] + (goal[k] - start[k]) * a for k in goal}
            self._robot.send_action({f"{k}.pos": v for k, v in cmd.items()})
            self.state["joints"] = cmd
            time.sleep(1 / FPS)
        time.sleep(0.12)
        return notes

    def _command(self, mode: str, fn):
        """Run a motion command: stops teleop, serializes on the bus, reports Cancelled as a stop."""
        self.stop_teleop()
        with self._lock:
            self.connect()
            self._cancel.clear()
            self.state.update(mode=mode, last_error="")
            try:
                return self.note(fn())
            except Cancelled:
                return self.note("Stopped. Holding position.")
            except Exception as e:
                self.state["last_error"] = f"{type(e).__name__}: {e}"
                raise
            finally:
                self.state["mode"] = "idle"
                self.touch_idle_timer()

    def stop(self) -> str:
        """Halt any motion or teleop at the next step; the arm holds where it is."""
        self.stop_count += 1
        self._cancel.set()
        self.stop_teleop()
        return self.note("Stop requested.")

    def move(self, targets: dict[str, float], speed=DEFAULT_SPEED) -> str:
        def run():
            notes = self._move(targets, speed)
            return f"Now at: {fmt(self.present())}" + (f" | Clamped: {'; '.join(notes)}" if notes else "")
        return self._command("moving", run)

    def nudge(self, deltas: dict[str, float], speed=30.0) -> str:
        def run():
            now = self.present()
            notes = self._move({k: now[k] + d for k, d in deltas.items()}, speed)
            return f"Now at: {fmt(self.present())}" + (f" | Clamped: {'; '.join(notes)}" if notes else "")
        return self._command("moving", run)

    def gripper(self, percent_open: float, speed=60.0) -> str:
        def run():
            self._move({"gripper": percent_open}, speed)
            return f"Gripper at {self.present()['gripper']:.0f}%"
        return self._command("gripper", run)

    def go_to_pose(self, name: str, speed=DEFAULT_SPEED) -> str:
        poses = self.load_poses()
        if name not in poses:
            return f"No pose named '{name}'. Saved: {', '.join(poses)}"

        def run():
            notes = self._move(poses[name], speed)
            return f"At '{name}': {fmt(self.present())}" + (f" | Clamped: {'; '.join(notes)}" if notes else "")
        return self._command(f"pose: {name}", run)

    def gesture(self, name: str, repeats=3) -> str:
        if name not in GESTURES:
            return f"Unknown gesture. Options: {', '.join(GESTURES)}."
        repeats = max(1, min(int(repeats), 8))

        def run():
            before = self.present()
            mv = self._move
            if name == "wave":
                mv({**RAISED, "gripper": 40.0}, 35)
                for _ in range(repeats):
                    mv({"wrist_flex": 30.0}, 80)
                    mv({"wrist_flex": -30.0}, 80)
                mv({"wrist_flex": 0.0}, 80)
            elif name in ("nod", "shake"):
                if before["shoulder_lift"] < -60:  # folded at rest: sit up first so the motion is visible
                    mv(RAISED, 35)
                joint, amp = ("wrist_flex", 20.0) if name == "nod" else ("shoulder_pan", 15.0)
                center = self._centered(joint, amp)
                for _ in range(repeats):
                    mv({joint: center + amp}, 70)
                    mv({joint: center - amp}, 70)
                mv({joint: center}, 70)
            elif name == "look_around":
                if before["shoulder_lift"] < -60:
                    mv(RAISED, 35)
                center = self._centered("shoulder_pan", 40)
                for _ in range(min(repeats, 2)):
                    mv({"shoulder_pan": center + 40}, 30)
                    mv({"shoulder_pan": center - 40}, 30)
                mv({"shoulder_pan": center}, 30)
            elif name == "garba":
                mv({**RAISED, "gripper": 50.0}, 35)
                pan = self._centered("shoulder_pan", 22)
                roll = min(max(self.present()["wrist_roll"], -130.0), 130.0)
                for _ in range(repeats):
                    for side in (1, -1):  # sway with a bounce and a wrist twirl, then clap the gripper
                        mv({"shoulder_pan": pan + 22 * side, "wrist_flex": 15.0 * side,
                            "wrist_roll": roll + 40 * side, "shoulder_lift": -8.0 * side}, 90)
                        mv({"gripper": 10.0}, 100)
                        mv({"gripper": 50.0}, 100)
                mv({"shoulder_pan": pan, "wrist_flex": 0.0, "shoulder_lift": 0.0, "wrist_roll": roll + 45}, 90)
                mv({"wrist_roll": roll - 45}, 100)  # finishing twirl
                mv({"wrist_roll": roll}, 100)
            mv(before, 35)
            return f"Did '{name}' and returned to: {fmt(self.present())}"
        return self._command(f"gesture: {name}", run)

    def _centered(self, joint: str, amp: float) -> float:
        """Current position of joint, pulled inside its range so a +/-amp swing stays symmetric."""
        lo, hi = self.limits[joint]
        return min(max(self.present()[joint], lo + amp), hi - amp)

    # ------------------------------------------------------------ teleop (leader arm drives the follower)
    def start_teleop(self, leader_port="COM12", leader_id="my_leader") -> str:
        if self.state["teleop"]:
            return "Teleop is already running."
        from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

        with self._lock:
            self.connect()
            self._cancel.clear()
            leader = SO101Leader(SO101LeaderConfig(port=leader_port, id=leader_id))
            leader.connect(calibrate=False)
            self.state["mode"] = "teleop: aligning"
            try:  # ease the follower to the leader's pose first so it never snaps
                target = {k.removesuffix(".pos"): v for k, v in leader.get_action().items()}
                self._move(target, 30)
            except BaseException:
                leader.disconnect()
                self.state["mode"] = "idle"
                raise
        self._teleop_stop.clear()
        self._teleop_thread = threading.Thread(target=self._teleop_loop, args=(leader,), daemon=True)
        self._teleop_thread.start()
        return self.note("Teleop on: move the leader arm.")

    def _teleop_loop(self, leader) -> None:
        errors = 0
        self.state.update(teleop=True, mode="teleop")
        if self._idle_timer is not None:
            self._idle_timer.cancel()
        with self._lock:
            try:
                while not self._teleop_stop.is_set() and not self._cancel.is_set():
                    t0 = time.perf_counter()
                    try:
                        target = {k.removesuffix(".pos"): v for k, v in leader.get_action().items()}
                        target, _ = self.clamp(target)
                        self._robot.send_action({f"{k}.pos": v for k, v in target.items()})
                        self.state["joints"] = target
                        errors = 0
                    except Exception as e:  # noqa: BLE001 - a flaky read shouldn't end the session at once
                        errors += 1
                        if errors >= 10:
                            self.state["last_error"] = f"Teleop stopped after repeated errors: {e}"
                            break
                    time.sleep(max(0.0, 1 / 50 - (time.perf_counter() - t0)))
            finally:
                try:
                    leader.disconnect()
                except Exception:  # noqa: BLE001
                    pass
                self.state.update(teleop=False, mode="idle")
                self.note("Teleop off. Holding position.")
                self.touch_idle_timer()

    def stop_teleop(self) -> None:
        if self._teleop_thread is not None and self._teleop_thread.is_alive() \
                and self._teleop_thread is not threading.current_thread():
            self._teleop_stop.set()
            self._teleop_thread.join(timeout=3)
        self._teleop_thread = None

    # ------------------------------------------------------------ idle auto-park
    def touch_idle_timer(self) -> None:
        if self._idle_timer is not None:
            self._idle_timer.cancel()
        if self.idle_release_s > 0 and self._robot is not None:
            self._idle_timer = threading.Timer(self.idle_release_s, self._idle_release)
            self._idle_timer.daemon = True
            self._idle_timer.start()

    def _idle_release(self) -> None:
        if self.state["teleop"]:
            return
        if self._lock.acquire(timeout=1):
            try:
                if self._robot is not None:
                    self.note(f"Idle for {self.idle_release_s:.0f}s.")
                    self.park_and_release()
            finally:
                self._lock.release()


def fmt(pose: dict[str, float]) -> str:
    return ", ".join(f"{k}={pose[k]:.1f}" for k in JOINTS if k in pose)
