"""Smoke test: start server.py over stdio like Claude Code does, list its tools and call a few.

Usage: python test_client.py TOOL[:json-args] ...   e.g.  python test_client.py status "gesture:{\"name\":\"wave\"}" release
"""

import asyncio
import json
import sys
from pathlib import Path

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client


async def main(calls):
    params = StdioServerParameters(command=sys.executable, args=[str(Path(__file__).parent / "server.py")])
    async with stdio_client(params) as (read, write), ClientSession(read, write) as session:
        await session.initialize()
        tools = await session.list_tools()
        print("tools:", ", ".join(t.name for t in tools.tools))
        for call in calls:
            name, _, args = call.partition(":")
            result = await session.call_tool(name, json.loads(args) if args else {})
            for block in result.content:
                text = getattr(block, "text", None)
                print(f"--- {name}\n{text if text is not None else f'<{block.type} {getattr(block, "mimeType", "")}>'}")


asyncio.run(main(sys.argv[1:]))
