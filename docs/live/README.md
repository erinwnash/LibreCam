# Live connection: scripts and AI assistants drive the open window

The script console runs Python on a copy of the project, in its own process. The live connection is the
other way round: a program outside LibreCam drives the window you have open. It tracks, solves, exports,
changes settings and runs menu commands on the project in front of you, and you watch it happen. Each
change goes through the same code the menus use, so you can undo it the same way.

## Turning it on

**Scripts > Live Connection.** It is off by default, and it is off again every time LibreCam starts. While
it is on:

- LibreCam listens on `127.0.0.1` only, on a port the system picks. It never makes an outgoing connection
  and accepts nothing from other computers.
- It writes a connection file, `live-connection.json`, to LibreCam's settings folder:
  - Linux: `~/.config/LibreCam/LibreCam/`
  - Windows: `%LOCALAPPDATA%\LibreCam\LibreCam\`
  - macOS: `~/Library/Preferences/LibreCam/`

  The file holds the port and a fresh random token, and only your account can read it. A program must
  send that token before the window will do anything for it.
- The status bar shows how many programs are connected.

Turning the connection off, or quitting, closes every connection and removes the file. Each new start
makes a new token, so an old file opens nothing.

## From Python

`tools/live/librecam_live.py` uses only the standard library:

```python
import sys; sys.path.insert(0, "/path/to/LibreCam/tools/live")
import librecam_live

lc = librecam_live.connect()
print(lc.call("app.status"))
lc.call("solve")            # returns at once; the window runs the solve
lc.wait_idle()              # polls app.status until the step is done
print(lc.call("health")["rms_px"])
lc.call("export", exporter="nuke", folder="/shots/sh010/export")
```

## From an AI assistant (MCP)

`tools/live/librecam_mcp.py` is an MCP server that talks over stdio. Register it with your client. For
Claude Code:

```sh
claude mcp add librecam -- python3 /path/to/LibreCam/tools/live/librecam_mcp.py
```

With `--allow-python` it adds `run_python`, which keeps one Python session alive between calls, with `lc`
already connected. The assistant can then script the shot step by step, much as it would at an
interactive prompt. That amounts to letting it run any Python on your computer, so it stays off unless
you ask for it.

An assistant that reads your project may send what it reads to its own service. That is the assistant's
doing, under its terms. LibreCam sends nothing itself.

## Methods

Send `methods` to get the full list, with each method's parameters. The list includes:

| Method | What it does |
|---|---|
| `app.status` | What is open, the frames, whether a step is running (`busy`), the last rms |
| `project.get` / `project.open` / `project.save` | The project as JSON; open a project file; save |
| `sequence.open`, `frame.show` | Open a sequence; show a frame |
| `trackers.list` | Each tracker's id, name, point group and frame range |
| `track`, `solve`, `track_and_solve`, `cancel` | Run or stop the steps, as the menus do. Each returns at once: poll `app.status` |
| `health` | The last solve's report |
| `exporters`, `export` | The export formats; write an export (settings as each exporter takes them) |
| `pipeline.get` / `pipeline.set` | The project's pipeline settings (folders, name template) |
| `objects.list` | Rigid objects and the hard-surface refinement's findings |
| `planes.list` / `planes.set` / `planes.corner_pin` | Flat surfaces solved as planes; mark a group flat; write its Nuke corner pin |
| `menu.list`, `menu.trigger` | Every menu command by path (`"Calc > Solve"`); run one, as a click would |
| `view.grab` | A PNG of the window |

A menu command that opens a dialog waits until you close the dialog.

## Protocol

JSON-RPC 2.0, one JSON object per line, in both directions. The first request must be
`{"jsonrpc":"2.0","id":1,"method":"hello","params":{"token":"..."}}`. Errors carry a code and a message:

| Code | Meaning |
|---|---|
| -32001 | No hello, or the wrong token |
| -32000 | The method ran and refused; the message says why |
| -32700 / -32600 / -32601 / -32602 | The standard JSON-RPC errors |

Calls run on the window's thread, one at a time, so they never race the window.
