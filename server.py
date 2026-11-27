"""MCP server that lets Claude drive the SO-101 follower arm (and look at it through a camera).

Run by an MCP client over stdio:  python server.py
Settings come from environment variables:
  SO101_PORT            serial port of the follower arm (default COM13; e.g. /dev/ttyACM0 on Linux)
  SO101_ID              LeRobot calibration id of the follower (default my_follower)
  SO101_IDLE_RELEASE_S  park and release torque after this many idle seconds (default 180; 0 = never)
  SO101_APP_URL         optional: base URL of a local app that owns the serial port (e.g. http://127.0.0.1:8765)

The server opens the port itself through so101_core.Arm, which clamps targets to the calibrated range, caps
speed, parks at rest before releasing torque, and parks after SO101_IDLE_RELEASE_S seconds idle. If
SO101_APP_URL is set and that app answers, every tool is forwarded to its HTTP API instead, so a desktop UI can
own the port and show the motion live. Nothing prints to stdout: stdout is the MCP channel. Logs go to stderr.
"""

import atexit
import json
import logging
import os
import sys
import urllib.error
import urllib.request

from mcp.server.mcpserver import Image, MCPServer

from so101_core import DEFAULT_SPEED, GESTURES, JOINTS, Arm, fmt

logging.basicConfig(stream=sys.stderr, level=logging.INFO, format="%(asctime)s %(name)s %(message)s")
log = logging.getLogger("so101-mcp")
APP = os.environ.get("SO101_APP_URL", "").rstrip("/")  # empty: drive the arm directly

arm = Arm(os.environ.get("SO101_PORT", "COM13"), os.environ.get("SO101_ID", "my_follower"),
          idle_release_s=float(os.environ.get("SO101_IDLE_RELEASE_S", "180")))

mcp = MCPServer(
    name="so101",
    instructions=(
        "Controls a real SO-101 robot arm on the user's desk. Joint angles are degrees, 0 = middle of the "
        "calibrated range; the gripper is 0 (closed) to 100 (open). Call status first. Prefer named poses and "
        "gestures; for custom moves change a few joints at a time at modest speed. Use look() to check the "
        "scene with a camera when one is available. Call release() when finished: it parks the arm at rest "
        "and turns torque off."
    ),
)


def _app_up() -> bool:
    if not APP:
        return False
    try:
        urllib.request.urlopen(f"{APP}/api/state", timeout=0.4)
        return True
    except OSError:
        return False


def _app(path: str, body: dict | None = None) -> str:
    """POST to the running app and wait for the command to finish."""
    req = urllib.request.Request(f"{APP}{path}?wait=true", data=json.dumps(body or {}).encode(),
                                 headers={"Content-Type": "application/json"}, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=600) as r:
            data = json.loads(r.read())
    except urllib.error.HTTPError as e:
        return f"ERROR from the app at {APP}: {e.read().decode(errors='replace')}"
    return str(data.get("result", data))


def _local(fn, *args) -> str:
    try:
        return fn(*args)
    except Exception as e:  # noqa: BLE001 - report hardware errors to the model instead of crashing
        log.exception("robot command failed")
        return f"ERROR: {type(e).__name__}: {e}"


@atexit.register
def _on_exit() -> None:
    if arm.connected:
        try:
            log.info(arm.park_and_release())
        except Exception:  # noqa: BLE001
            log.exception("could not park on exit")


# ---------------------------------------------------------------- tools
@mcp.tool()
def status() -> str:
    """Connect if needed and report joint angles (degrees; gripper 0-100), joint limits, motor temperatures
    and supply voltage."""
    if _app_up():
        return f"(via {APP})\n" + _app("/api/status")
    return _local(arm.status_text)


@mcp.tool()
def move_joints(
    shoulder_pan: float | None = None,
    shoulder_lift: float | None = None,
    elbow_flex: float | None = None,
    wrist_flex: float | None = None,
    wrist_roll: float | None = None,
    gripper: float | None = None,
    speed: float = DEFAULT_SPEED,
) -> str:
    """Move joints to absolute targets (degrees; gripper 0-100). Omitted joints hold still.
    speed is deg/s for the joint that travels furthest (5-100, default 40). Targets outside a joint's
    calibrated range are clamped."""
    targets = {k: v for k, v in locals().items() if k in JOINTS and v is not None}
    if not targets:
        return "No joint targets given."
    if _app_up():
        return _app("/api/move", {"joints": targets, "speed": speed})
    return _local(arm.move, targets, speed)


@mcp.tool()
def nudge(
    shoulder_pan: float = 0,
    shoulder_lift: float = 0,
    elbow_flex: float = 0,
    wrist_flex: float = 0,
    wrist_roll: float = 0,
    gripper: float = 0,
    speed: float = 30.0,
) -> str:
    """Move joints by relative amounts (degrees; gripper in 0-100 units) from where they are now."""
    deltas = {k: v for k, v in locals().items() if k in JOINTS and v}
    if not deltas:
        return "No changes given."
    if _app_up():
        return _app("/api/nudge", {"joints": deltas, "speed": speed})
    return _local(arm.nudge, deltas, speed)


@mcp.tool()
def gripper(percent_open: float, speed: float = 60.0) -> str:
    """Open or close the gripper: 0 = closed, 100 = fully open."""
    if _app_up():
        return _app("/api/gripper", {"percent": percent_open, "speed": speed})
    return _local(arm.gripper, percent_open, speed)


@mcp.tool()
def go_to_pose(name: str, speed: float = DEFAULT_SPEED) -> str:
    """Move to a saved pose by name (see list_poses). 'rest' is the folded parking pose, 'face_me' turns
    toward the user."""
    if _app_up():
        return _app("/api/pose", {"name": name, "speed": speed})
    return _local(arm.go_to_pose, name, speed)


@mcp.tool()
def save_pose(name: str) -> str:
    """Save the arm's current joint angles under a name, for go_to_pose later."""
    if _app_up():
        return _app("/api/pose/save", {"name": name})
    return _local(arm.save_pose, name)


@mcp.tool()
def list_poses() -> str:
    """List saved poses and their joint angles."""
    poses = arm.load_poses()
    return "\n".join(f"{n}: {fmt(p)}" for n, p in poses.items()) or "No saved poses."


@mcp.tool()
def gesture(name: str, repeats: int = 3) -> str:
    """Play a gesture, then return to the pose the arm was in before.
    Gestures: wave (raise arm, wave the wrist), nod (yes), shake (no), look_around (slow base sweep),
    garba (sway, bounce, wrist twirls and gripper claps)."""
    if name not in GESTURES:
        return f"Unknown gesture. Options: {', '.join(GESTURES)}."
    if _app_up():
        return _app("/api/gesture", {"name": name, "repeats": repeats})
    return _local(arm.gesture, name, repeats)


@mcp.tool()
def release() -> str:
    """Park the arm at its rest pose and turn torque off (motors go limp). Call this when done."""
    if _app_up():
        return _app("/api/release")
    return _local(arm.park_and_release)


@mcp.tool(structured_output=False)
def look(camera: int = 0) -> Image | str:
    """Take a photo with a camera (OpenCV index, usually 0 or 1) to see the arm and its surroundings.
    If a companion app (SO101_APP_URL) is showing a live camera, that camera's latest frame is used."""
    if _app_up():
        try:
            with urllib.request.urlopen(f"{APP}/api/camera/snapshot.jpg", timeout=3) as r:
                return Image(data=r.read(), format="jpeg")
        except OSError:
            pass  # app has no live camera; open one directly below
    import cv2

    backend = cv2.CAP_DSHOW if sys.platform == "win32" else cv2.CAP_ANY  # DirectShow opens fastest on Windows
    cap = cv2.VideoCapture(camera, backend)
    try:
        if not cap.isOpened():
            return f"Camera {camera} could not be opened. Try another index (0-4)."
        frame = None
        for _ in range(8):  # let auto-exposure settle
            ok, f = cap.read()
            if ok:
                frame = f
        if frame is None:
            return f"Camera {camera} opened but returned no frames (a phone webcam app may not be connected)."
        if frame.mean() < 3:
            return f"Camera {camera} returned a black frame (a virtual camera with no source?). Try another index."
        h, w = frame.shape[:2]
        if w > 1024:
            frame = cv2.resize(frame, (1024, round(h * 1024 / w)))
        ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
        return Image(data=jpg.tobytes(), format="jpeg")
    finally:
        cap.release()


if __name__ == "__main__":
    mcp.run()
