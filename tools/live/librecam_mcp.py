"""MCP server for LibreCam: lets an AI assistant (Claude Code, Claude Desktop, any MCP client) drive an open
LibreCam window through the live connection.

Turn the connection on in the window (Scripts > Live Connection), then register this server with the client, for
example with Claude Code:

    claude mcp add librecam -- python3 /path/to/LibreCam/tools/live/librecam_mcp.py

Tools: the window's methods (status, project, trackers, track, solve, health, export, pipeline settings, objects,
menu commands, a picture of the window), plus `call_method` for anything else the window offers. With
``--allow-python`` a `run_python` tool runs code in one persistent Python namespace where ``lc`` is the live
connection, so an assistant can script the shot step by step; that is as much as running Python on this computer,
so it is off unless asked for.

Speaks MCP over stdio (newline-delimited JSON-RPC 2.0). Standard library only; Python 3.9 or later.
"""
from __future__ import annotations

import argparse
import ast
import contextlib
import io
import json
import sys
import traceback
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parent))
import librecam_live  # noqa: E402

SERVER_VERSION = "0.1.0"
PROTOCOL_VERSIONS = ("2025-06-18", "2025-03-26", "2024-11-05")

EMPTY = {"type": "object", "properties": {}}

# (tool name, window method, description, input schema). The window's own descriptions are richer; these are what
# the tool list shows before a window is open.
TOOLS = [
    ("app_status", "app.status", "What the LibreCam window has open (sequence, frames, project) and whether a step "
     "is running.", EMPTY),
    ("project_get", "project.get", "The open project as JSON: camera, trackers, solved poses and points.", EMPTY),
    ("project_open", "project.open", "Open a LibreCam project file in the window.",
     {"type": "object", "properties": {"path": {"type": "string"}}, "required": ["path"]}),
    ("project_save", "project.save", "Save the project (to `path` when given, else over the file in use).",
     {"type": "object", "properties": {"path": {"type": "string"}}}),
    ("sequence_open", "sequence.open", "Open an image sequence (a file of it, or plate.####.exr).",
     {"type": "object", "properties": {"spec": {"type": "string"}, "first": {"type": "integer"},
                                       "last": {"type": "integer"}}, "required": ["spec"]}),
    ("frame_show", "frame.show", "Show a frame in the viewer.",
     {"type": "object", "properties": {"frame": {"type": "integer"}}, "required": ["frame"]}),
    ("trackers_list", "trackers.list", "Every tracker: id, name, point group, frames covered.", EMPTY),
    ("track", "track", "Track every tracker. Returns at once; poll app_status until busy is false.", EMPTY),
    ("solve", "solve", "Solve the camera. Returns at once; poll app_status until busy is false.", EMPTY),
    ("track_and_solve", "track_and_solve", "Track, then solve. Returns at once; poll app_status.", EMPTY),
    ("cancel", "cancel", "Stop the running step.", EMPTY),
    ("health", "health", "The last solve's health: rms error, frames, notes, tracks judged bad.", EMPTY),
    ("exporters", "exporters", "The export formats (nuke, maya, blender, usd, alembic, colmap, ...).", EMPTY),
    ("export", "export", "Export the solved shot with an exporter into a folder.",
     {"type": "object", "properties": {"exporter": {"type": "string"}, "folder": {"type": "string"},
                                       "settings": {"type": "object"}}, "required": ["exporter", "folder"]}),
    ("pipeline_get", "pipeline.get", "The project's pipeline settings (folders, name template, fields).", EMPTY),
    ("pipeline_set", "pipeline.set", "Set the project's pipeline settings.",
     {"type": "object", "properties": {"settings": {"type": "object"}}, "required": ["settings"]}),
    ("objects_list", "objects.list", "Rigid (hard-surface) objects solved in the shot and their quality.", EMPTY),
    ("planes_list", "planes.list", "Flat hard surfaces (planar groups) solved in 2D and their quality.", EMPTY),
    ("planes_set", "planes.set", "Mark an object group as a flat surface (or not).",
     {"type": "object", "properties": {"group": {"type": "integer"}, "planar": {"type": "boolean"}},
      "required": ["group", "planar"]}),
    ("planes_corner_pin", "planes.corner_pin", "Write a planar group's corner pin as a Nuke CornerPin2D script.",
     {"type": "object", "properties": {"group": {"type": "integer"}, "folder": {"type": "string"},
                                       "frame_offset": {"type": "integer"}}, "required": ["group", "folder"]}),
    ("menu_list", "menu.list", "Every menu command of the window, enabled or not.", EMPTY),
    ("menu_trigger", "menu.trigger", "Run a menu command by its path, e.g. \"Calc > Solve\".",
     {"type": "object", "properties": {"path": {"type": "string"}}, "required": ["path"]}),
    ("view_grab", "view.grab", "A picture of the LibreCam window.",
     {"type": "object", "properties": {"width": {"type": "integer"}}}),
]


class Bridge:
    def __init__(self, allow_python: bool):
        self.allow_python = allow_python
        self.lc: librecam_live.LiveConnection | None = None
        self.namespace: dict[str, Any] = {"__name__": "librecam_session"}

    def live(self) -> librecam_live.LiveConnection:
        if self.lc is None:
            self.lc = librecam_live.connect()
            self.namespace["lc"] = self.lc
            self.namespace["librecam_live"] = librecam_live
        return self.lc

    def call_window(self, method: str, params: dict) -> Any:
        try:
            return self.live().call(method, **params)
        except (OSError, librecam_live.LiveError) as e:
            if isinstance(e, OSError) or (isinstance(e, librecam_live.LiveError) and e.code is None):
                self.lc = None  # the window went away: connect afresh next time
            raise

    # ---- MCP ---------------------------------------------------------------------------------------------------

    def tools(self) -> list[dict]:
        out = [{"name": name, "description": desc, "inputSchema": schema} for name, _, desc, schema in TOOLS]
        out.append({"name": "call_method",
                    "description": "Call any method of the LibreCam window by name (see the `methods` method).",
                    "inputSchema": {"type": "object", "properties": {"method": {"type": "string"},
                                                                     "params": {"type": "object"}},
                                    "required": ["method"]}})
        if self.allow_python:
            out.append({"name": "run_python",
                        "description": "Run Python in one persistent namespace where `lc` is the live connection to "
                                       "the LibreCam window (lc.call(method, **params), lc.wait_idle()). Variables "
                                       "persist between calls. Prints and the value of a final expression are "
                                       "returned.",
                        "inputSchema": {"type": "object", "properties": {"code": {"type": "string"}},
                                        "required": ["code"]}})
        return out

    def call_tool(self, name: str, args: dict) -> dict:
        try:
            if name == "run_python":
                if not self.allow_python:
                    return text_result("run_python is off; start the server with --allow-python", error=True)
                return text_result(self.run_python(str(args.get("code", ""))))
            if name == "call_method":
                result = self.call_window(str(args["method"]), dict(args.get("params") or {}))
            else:
                match = [t for t in TOOLS if t[0] == name]
                if not match:
                    return text_result(f"no tool {name}", error=True)
                result = self.call_window(match[0][1], args)
            if isinstance(result, dict) and result.get("mime") == "image/png" and "base64" in result:
                return {"content": [{"type": "image", "data": result["base64"], "mimeType": "image/png"}]}
            return text_result(json.dumps(result, indent=2))
        except librecam_live.LiveError as e:
            return text_result(str(e), error=True)
        except (OSError, KeyError, TypeError, ValueError) as e:
            return text_result(f"{type(e).__name__}: {e}", error=True)

    def run_python(self, code: str) -> str:
        try:
            self.live()
        except librecam_live.LiveError as e:
            self.namespace["lc"] = None
            prefix = f"(no live connection yet: {e})\n"
        else:
            prefix = ""
        out = io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
            try:
                # A final bare expression is evaluated and shown, as at an interactive prompt.
                parsed = ast.parse(code, mode="exec")
                last = None
                if parsed.body and isinstance(parsed.body[-1], ast.Expr):
                    last = ast.Expression(parsed.body.pop().value)
                exec(compile(parsed, "<run_python>", "exec"), self.namespace)  # noqa: S102
                if last is not None:
                    value = eval(compile(last, "<run_python>", "eval"), self.namespace)  # noqa: S307
                    if value is not None:
                        print(repr(value))
            except Exception:  # noqa: BLE001 - the traceback is the answer
                traceback.print_exc()
        return prefix + out.getvalue()


def text_result(text: str, error: bool = False) -> dict:
    result: dict[str, Any] = {"content": [{"type": "text", "text": text}]}
    if error:
        result["isError"] = True
    return result


def respond(id_: Any, result: Any = None, error: dict | None = None) -> None:
    message: dict[str, Any] = {"jsonrpc": "2.0", "id": id_}
    if error is not None:
        message["error"] = error
    else:
        message["result"] = result
    sys.stdout.write(json.dumps(message) + "\n")
    sys.stdout.flush()


def serve(bridge: Bridge) -> None:
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        try:
            request = json.loads(line)
        except json.JSONDecodeError as e:
            respond(None, error={"code": -32700, "message": f"not JSON: {e}"})
            continue
        method = request.get("method")
        id_ = request.get("id")
        params = request.get("params") or {}
        if id_ is None:
            continue  # notifications: initialized, cancelled; nothing to answer
        if method == "initialize":
            asked = params.get("protocolVersion")
            respond(id_, {
                "protocolVersion": asked if asked in PROTOCOL_VERSIONS else PROTOCOL_VERSIONS[0],
                "capabilities": {"tools": {"listChanged": False}},
                "serverInfo": {"name": "librecam", "version": SERVER_VERSION},
                "instructions": "Drives an open LibreCam window (a match-move tracker). The person turns the live "
                                "connection on in the window (Scripts > Live Connection). Steps such as track and "
                                "solve return at once: poll app_status until busy is false, then read health.",
            })
        elif method == "ping":
            respond(id_, {})
        elif method == "tools/list":
            respond(id_, {"tools": bridge.tools()})
        elif method == "tools/call":
            respond(id_, bridge.call_tool(str(params.get("name", "")), dict(params.get("arguments") or {})))
        else:
            respond(id_, error={"code": -32601, "message": f"method not found: {method}"})


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--allow-python", action="store_true",
                        help="offer run_python: persistent Python with the live connection as `lc`")
    args = parser.parse_args(argv)
    serve(Bridge(args.allow_python))
    return 0


if __name__ == "__main__":
    sys.exit(main())
