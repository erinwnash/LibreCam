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
import base64
import contextlib
import io
import json
import os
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


def _object(required=(), **properties) -> dict:
    return {"type": "object", "properties": properties, "required": list(required)}


_STR = {"type": "string"}
_INT = {"type": "integer"}
_BOOL = {"type": "boolean"}
_NUM = {"type": "number"}

# --headless: the server's own librecam.Session, no window. The judging and pictures are in librecam_agent.py, the
# working instructions in agent_instructions.md.
_IDS = {"type": "array", "items": {"type": "integer"}}
HEADLESS_TOOLS = [
    ("guide", "How to track a shot well here. Read it before starting.", EMPTY),
    ("camera_sheet", "Read a camera sheet (Markdown or 'key: value' text, from a file or given inline), apply what it "
                     "gives, and return what to ask the person about.", _object(path=_STR, text=_STR)),
    ("open_sequence", "Open a plate: a folder of frames, one frame of it, or a pattern. Starts a new shot.",
     _object(("spec",), spec=_STR, first=_INT, last=_INT)),
    ("load_project", "Load a saved LibreCam project, with the footage it names.", _object(("path",), path=_STR)),
    ("status", "What is loaded: frames, size, tracks, camera information, questions still open.", EMPTY),
    ("view_frame", "A picture of a plate frame with its tracks marked and numbered (red: flagged). `region` "
                   "[x, y, width, height] in plate pixels enlarges that part.",
     _object(("frame",), frame=_INT, region={"type": "array", "items": _NUM})),
    ("exclude", "Keep tracking off a moving thing: a polygon in plate pixels, drawn on `frame`.",
     _object(("polygon", "frame"), polygon={"type": "array", "items": {"type": "array", "items": _NUM}}, frame=_INT,
             name=_STR)),
    ("track", "Autotrack the plate (waits), then judge the result.", _object(target_points=_INT, seed=_INT)),
    ("drift_report", "Judge the tracks as they are: coverage per frame and tracks that move unlike the picture "
                     "around them.", EMPTY),
    ("add_track", "Add a track of your own on a feature at plate pixel (x, y) on `frame`, followed both ways.",
     _object(("frame", "x", "y"), frame=_INT, x=_NUM, y=_NUM)),
    ("disable_tracks", "Switch tracks off (kept in the project, out of the solve).", _object(("ids",), ids=_IDS)),
    ("trim_track", "Cut the bad frames first..last out of a track and switch that piece off.",
     _object(("id", "first", "last"), id=_INT, first=_INT, last=_INT)),
    ("undo", "Undo the last track edit.", EMPTY),
    ("solve", "Solve the camera (waits), then judge the result.",
     _object(self_calibrate=_BOOL, fit_lens=_BOOL, variable_focal=_BOOL, rolling_shutter=_NUM)),
    ("exporters", "The export formats available.", EMPTY),
    ("finish", "Save <shot>_AUTO.json into `folder` and, only if the solve passes, write the exports there.",
     _object(folder=_STR, shot=_STR, exports={"type": "array", "items": _STR})),
]


def _guide() -> str:
    path = Path(__file__).resolve().parent / "agent_instructions.md"
    return path.read_text(encoding="utf-8") if path.is_file() else "agent_instructions.md is missing"


class Headless:
    """The tools of --headless, over one librecam.Session."""

    def __init__(self, module_dir: str | None):
        # In a package this script is in bin/live and the module in bin.
        beside = Path(__file__).resolve().parent.parent
        for folder in (module_dir, str(beside)):
            if folder and list(Path(folder).glob("librecam*.pyd")) + list(Path(folder).glob("librecam*.so")):
                sys.path.insert(0, folder)
                break
        try:
            import librecam
            import librecam_agent
        except ImportError as e:
            raise SystemExit(f"--headless needs the librecam Python module (--module-dir, or PYTHONPATH): {e}")
        self.librecam = librecam
        self.agent = librecam_agent
        self.session = librecam.Session()
        self.footage: str | None = None
        self.sheet: dict = {}
        self.focal_given = False
        self.last_verdict: dict | None = None
        self.flagged: set[int] = set()

    def tools(self) -> list[dict]:
        return [{"name": n, "description": d, "inputSchema": s} for n, d, s in HEADLESS_TOOLS]

    # ---- helpers

    def project(self) -> dict:
        return json.loads(self.session.project_json())

    def apply_sheet(self) -> list[str]:
        """What of the camera sheet could be put on the open shot."""
        done = []
        if self.footage is None or not self.sheet:
            return done
        width = self.project().get("camera", {}).get("image_width", 0)
        focal = self.agent.focal_pixels(self.sheet, width)
        if "lens_squeeze" in self.sheet and self.sheet["lens_squeeze"] != 1.0:
            self.session.set_squeeze(self.sheet["lens_squeeze"], "camera sheet")
            done.append("squeeze")
        if focal:
            self.session.set_known_focal(focal)
            self.focal_given = True
            done.append(f"focal length {focal:.1f} px")
        if "fps" in self.sheet:
            self.session.set_fps(self.sheet["fps"])
            done.append("frame rate")
        return done

    def status(self) -> dict:
        out: dict = {"footage": self.footage, "focal_given": self.focal_given, "camera_sheet": self.sheet,
                     "questions": self.agent.camera_questions(self.sheet)}
        if self.footage is not None:
            camera = self.project().get("camera", {})
            out.update(first_frame=self.session.first_frame, last_frame=self.session.last_frame,
                       width=camera.get("image_width"), height=camera.get("image_height"),
                       tracks=len(self.session.tracks()))
        else:
            out["tracks"] = len(self.session.tracks())
        return out

    def judge_tracks(self) -> dict:
        report = self.agent.judge_tracking(self.project(), self.session.first_frame, self.session.last_frame)
        self.flagged = {d["id"] for d in report["drifting"]}
        return report

    def finish(self, args: dict) -> dict:
        shot = args.get("shot") or self.sheet.get("shot") or (Path(self.footage).stem if self.footage else "shot")
        shot = "".join(c if c.isalnum() or c in "-_." else "_" for c in shot).strip("._") or "shot"
        folder = args.get("folder") or self.sheet.get("export_folder")
        if not folder:
            return {"written": [], "question": "Where should the project and exports be written?"}
        Path(folder).mkdir(parents=True, exist_ok=True)
        project = str(Path(folder) / f"{shot}_AUTO.json")
        self.session.save(project)
        verdict = self.judge()
        out = {"project": project, "verdict": verdict, "written": [project]}
        wanted = args.get("exports") or self.sheet.get("export") or []
        if verdict["verdict"] != "pass":
            out["exports_skipped"] = "the solve does not pass: only the _AUTO project was saved, for an artist to finish"
            return out
        if not wanted:
            out["question"] = "Which formats should be exported?"
            return out
        known = self.librecam.Session.exporters()
        for exporter in wanted:
            if exporter not in known:
                out.setdefault("unknown_exports", []).append({"asked": exporter, "available": known})
                continue
            out["written"] += self.session.export(exporter, str(folder), json.dumps({"name": f"{shot}_AUTO"}))
        return out

    def judge(self) -> dict:
        self.last_verdict = self.agent.judge_solve(self.session.health(), self.session.tracks(),
                                                   self.session.focal_report(), self.focal_given)
        self.flagged = set(self.last_verdict.get("poor_tracks", []))
        return self.last_verdict

    # ---- the tools

    def call(self, name: str, args: dict) -> Any:
        s = self.session
        if name == "guide":
            return _guide()
        if name == "camera_sheet":
            text = args.get("text")
            if text is None:
                text = Path(args["path"]).read_text(encoding="utf-8")
            parsed = self.agent.parse_camera_sheet(text)
            self.sheet = parsed["values"]
            return {**parsed, "applied": self.apply_sheet(),
                    "questions": self.agent.camera_questions(self.sheet) + parsed["problems"]}
        if name == "open_sequence":
            first = args.get("first", self.sheet.get("first_frame"))
            last = args.get("last", self.sheet.get("last_frame"))
            fresh = self.librecam.Session()
            fresh.open(args["spec"], (first, last) if first is not None and last is not None else None)
            self.session, self.footage, self.focal_given = fresh, args["spec"], False
            self.flagged, self.last_verdict = set(), None
            applied = self.apply_sheet()
            return {**self.status(), "applied": applied}
        if name == "load_project":
            fresh = self.librecam.Session()
            fresh.load(args["path"])
            # A project names its footage; the window reopens it itself, a script has to.
            data = json.loads(Path(args["path"]).read_text(encoding="utf-8"))
            sequence = (data.get("provenance") or {}).get("sequence") or {}
            footage = sequence.get("spec")
            if footage and Path(footage).exists():
                fresh.open(footage, (sequence["first"], sequence["last"]) if "first" in sequence and "last" in sequence
                           else None)
                fresh.load(args["path"])
            else:
                footage = None
            self.session, self.footage = fresh, footage
            self.focal_given = data.get("camera", {}).get("source") == "known"
            return self.status()
        if name == "save_project":
            s.save(args["path"])
            return {"saved": args["path"]}
        if name == "status":
            return self.status()
        if name == "view_frame":
            frame = int(args["frame"])
            marks = {i: t[frame] for i, t in self.agent.project_tracks(self.project()).items() if frame in t}
            png, mapping = self.agent.view_frame(s.frame_rgb(frame), marks, self.flagged, args.get("region"))
            return {"__png__": png, "frame": frame, "tracks_here": len(marks), **mapping}
        if name == "exclude":
            mask = s.add_roto_mask([tuple(p) for p in args["polygon"]], int(args["frame"]), args.get("name", ""))
            return {"mask": mask, "points_switched_off": s.apply_roto_masks()}
        if name == "track":
            made = s.track(**{k: args[k] for k in ("target_points", "seed") if k in args})
            return {**made, **self.judge_tracks()}
        if name == "drift_report":
            return self.judge_tracks()
        if name == "add_track":
            frame = int(args["frame"])
            track = s.add_tracker(frame, float(args["x"]), float(args["y"]))
            for forward in (True, False):
                try:
                    s.track_from(track, frame, forward)
                except RuntimeError:
                    pass  # at the end of the shot, or the feature is lost at once
            row = next((t for t in s.tracks() if t["id"] == track), None)
            if row is None or row["length"] < 2:
                return {"id": track, "followed": False, "advice": "pick a sharper corner with texture around it"}
            return {"id": track, "followed": True, "first_frame": row["first_frame"], "last_frame": row["last_frame"]}
        if name == "disable_tracks":
            for track in args["ids"]:
                s.set_track_weight(int(track), 0.0)
            return {"switched_off": args["ids"]}
        if name == "trim_track":
            piece = s.split_track(int(args["id"]), int(args["first"]), int(args["last"]))
            s.set_track_weight(piece, 0.0)
            return {"cut": [args["first"], args["last"]], "switched_off_piece": piece}
        if name == "undo":
            return {"undone": s.undo()}
        if name == "solve":
            keys = ("self_calibrate", "fit_lens", "variable_focal", "rolling_shutter")
            s.solve(**{k: args[k] for k in keys if k in args})
            return self.judge()
        if name == "exporters":
            return self.librecam.Session.exporters()
        if name == "export":
            return {"written": s.export(args["exporter"], args["folder"], json.dumps(args.get("settings") or {}))}
        if name == "finish":
            return self.finish(args)
        raise ValueError(f"no tool {name}")

    def call_tool(self, name: str, args: dict) -> dict:
        try:
            result = self.call(name, args)
        except Exception as e:  # noqa: BLE001 - the message is the answer
            return text_result(f"{type(e).__name__}: {e}", error=True)
        if isinstance(result, dict) and "__png__" in result:
            png = result.pop("__png__")
            return {"content": [{"type": "image", "data": base64.b64encode(png).decode("ascii"),
                                 "mimeType": "image/png"}, {"type": "text", "text": json.dumps(result)}]}
        return text_result(result if isinstance(result, str) else json.dumps(result, default=str))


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


# Where the protocol is written. Headless, the session's native code may print, so file descriptor 1 is pointed at
# stderr and the protocol keeps the original.
_protocol = None


def respond(id_: Any, result: Any = None, error: dict | None = None) -> None:
    message: dict[str, Any] = {"jsonrpc": "2.0", "id": id_}
    if error is not None:
        message["error"] = error
    else:
        message["result"] = result
    out = _protocol or sys.stdout
    out.write(json.dumps(message) + "\n")
    out.flush()


def serve(bridge: Bridge | Headless) -> None:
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
                "instructions": _guide() if isinstance(bridge, Headless) else "Drives an open LibreCam window (a match-move tracker). The person turns the live "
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
    parser.add_argument("--headless", action="store_true",
                        help="no window: the server runs its own session (needs the librecam Python module)")
    parser.add_argument("--module-dir", help="with --headless, the folder holding the librecam module")
    args = parser.parse_args(argv)
    if args.headless:
        global _protocol
        if args.allow_python:
            parser.error("--allow-python is for the window; it is not offered headless")
        _protocol = os.fdopen(os.dup(1), "w", encoding="utf-8", newline="\n")
        os.dup2(2, 1)
        sys.stdout = sys.stderr
        serve(Headless(args.module_dir))
        return 0
    serve(Bridge(args.allow_python))
    return 0


if __name__ == "__main__":
    sys.exit(main())
