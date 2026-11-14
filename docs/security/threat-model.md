# Threat model (v1)

Work order 14F. Findings live in [`review-v1.md`](review-v1.md). This page covers what LibreCam
protects, where untrusted data enters, and who might supply it. It describes the tree as of
2026-11-14 (branch `winter`, after `300ae5e`).

## Scope and assumptions

- LibreCam is a desktop tool (`librecam_gui`), a command-line tool (`librecam`), a C++ core
  library and an optional Python module. It runs with the user's own rights. Nothing in it is a
  service, it has no privileged component, and it does not listen on any port.
- The user is trusted. **The files the user opens are not.** Plates, projects, lens profiles and
  database records are passed around between studios, vendors, forums and community pull
  requests. Opening one should never run code or crash the program, and should never write
  anywhere except where the user asked.
- Plugins are code the user chose to install, and they are fully trusted (`docs/privacy.md`:
  "LibreCam does not sandbox plugins"). The aim is to keep a project file from *becoming* a
  plugin, not to sandbox plugins.
- Out of scope: the GPU path (`src/gpu`, Vulkan driver and loader), the OS and its file
  managers, the build and packaging chain (vcpkg, installers), and third-party library bugs
  except where LibreCam's use of a library makes them reachable.

## Assets

| Asset | Why it matters |
|---|---|
| **Source plates** (image sequences) | Often the only copy on set or at the vendor; overwriting one loses work that cannot be reshot. |
| **Project files and unsaved session state** | Hours of manual tracking. A crash loses everything since the last save. |
| **Other files the user can write** | Home directory, shared project folders on network storage. |
| **Exported data** (cameras, STMaps, DCC scripts) | Flows into other packages. A script someone else runs must not carry injected code. |
| **Privacy** (paths, user and host names in profiles and logs) | The privacy statement says nothing is sent and shared files are anonymised. |
| **Availability of the host** | A small file that eats all memory or swap hurts the whole workstation, not just LibreCam. |

## Attackers

1. **Sender of a crafted file** (most likely). Sends a project, lens or calibration profile,
   camera CSV/CHAN/JSON or plate that the user opens. Wants a crash or memory blow-up (nuisance,
   lost work), a write outside the chosen folder, or code execution.
2. **Contributor to the community lens database**. Submits YAML records through a pull request,
   or serves them through a mirror once a downloader exists. The same file reaches every user.
3. **Another local user, or anyone who can write to a shared project folder** (NFS/SMB share,
   world-writable temp). Can plant files or symlinks before LibreCam writes.
4. **Network attacker** between the user and a download server. Only relevant to the database
   downloader (not in the tree yet) and the developer tool `tools/data/fetch_zip_members.py`.
5. **Malicious plugin author.** Fully trusted once installed. Here the defence is only that
   installing is an explicit act, and that a project or plate cannot install or start a plugin.

## Trust boundaries

```
 untrusted files ──► parsers (core) ──► Project / LensProfile / ImageFrame ──► solver, tracker
   (JSON, YAML,        |                                                         |
    images, CSV)       | boundary 1: everything past this point assumes valid,   |
                       | bounded values                                          v
 user choices ──► file dialogs / CLI args ──► exporters, plate writers ──► filesystem
   (folders)           boundary 2: writes must stay inside the chosen folder and never
                       replace an input
 plugin code ──► Python host / node-plugin host ──► graph, panels (boundary 3: containment of
                       errors, not of privilege)
 network ──► database downloader (absent) ──► YAML database ──► SQLite cache (boundary 4)
```

## Entry points

### Project JSON (`src/core/project.cpp`)
- Read by GUI *Open project*, `librecam solve <project.json>`, `librecam track --project`,
  Python `librecam.normalize_project` and `librecam.solve`.
- nlohmann-json 3.12 parses iteratively, but unknown keys (`take_unknown`), `provenance` and other
  pass-through objects are copied and dumped recursively, so deep nesting reaches recursive code
  (SR-01).
- Numbers become `int` through `get<int>()` without a range check. Image size, frame numbers and
  ids are not bounded (SR-06). Nested sections: trackers (`src/core/tracker.cpp`), priors
  (`src/core/prior.cpp`), proxy spec (`src/core/proxy.cpp`), lens.
- Saved with write-to-`.tmp`-then-rename (SR-08).

### Lens profile and calibration profile JSON (`src/core/lens_profile.cpp`, `calib_profile.cpp`)
- Read by GUI *Open lens profile*, `--lens-profile`, and `librecam_gui --lens`.
  `load_lens_profile_with_sigma` tries the calibration form first, then the bare form.
- Same pass-through pattern as projects, so the same deep-nesting crash applies (SR-01).
- Shared on purpose. Anonymisation strips paths and names before sharing.

### Lens and sensor database (`src/core/database.cpp`)
- YAML files in data directories, parsed with yaml-cpp, turned into JSON and cached in SQLite.
- yaml-cpp limits nesting depth, but YAML aliases are expanded by `to_json` without a budget
  (SR-05).
- SQL is fixed text with bound parameters. The cache file is per-user and safe to delete; a
  tampered cache is treated as a local-attacker problem only.
- `DbBrowserModel::open` is not yet called from the app, so this path is reached from the core
  API and tests today.

### Image sequences (`src/core/image_source.cpp`, OpenImageIO 3.2)
- Format decoding is delegated to OIIO and its codec libraries (libtiff, OpenEXR, libpng,
  libjpeg, OpenJPEG ...). Their memory-safety bugs are the biggest native attack surface; keep
  them current through vcpkg.
- LibreCam converts every frame to float RGBA (a 4x to 8x increase over 8-bit data) and relies on
  OIIO's `limits:imagesize_MB` (32 GB) and `limits:channels` (1024) (SR-13).
- Frame numbers come from file names (up to 9 digits) and are used as vector indices for the
  grey-frame cache (SR-03).
- Directory scans follow symlinks for reading. That is harmless, because reading only reaches
  files the user can already read.

### Camera importers (`src/export/json_csv.cpp`, `chan.cpp`)
- `read_camera_csv`, `read_camera_chan` and `read_camera_json` are core API used by tests. The
  app has no import action yet. The JSON reader can throw (SR-11).

### STMap and OFX parameter files (`src/core/stmap.cpp`, `src/export/lens_export.cpp`)
- STMap metadata (JSON in an EXR attribute) is parsed with exceptions caught. Intrinsics are
  validated before a map is built.
- The lens exporter writes each map to a temp file under the system temp folder and reads it back
  (SR-08). It is not registered in the app's exporter list.

### Workspace store and keymaps (`src/app/panes/workspaces.cpp`, `commands/command_registry.cpp`)
- Per-user configuration under `$XDG_CONFIG_HOME` or `~/.config`, so the only writer is the user.
  The fallback without `HOME` is the shared `/var/tmp/libre-cam-user` (SR-08).
- Keymap import catches every exception. Pane layout parsing (`pane_manager.cpp`) is recursive,
  but the workspace store is not yet connected to it.

### Plugins and Python
- **Node plugins** (`src/app/python/node_plugins.cpp`): a C++ registration API that takes a
  callable. Parameter values are type and range checked, exceptions from the plugin are caught,
  and returned images are checked for size and finite pixels. This is containment of plugin
  errors, not a security boundary.
- **Panel host** (`src/app/python/panel_host.cpp`): `executeScript` is a stub that echoes text
  (SR-14). No interpreter is embedded and nothing calls `exec` or `eval`. Once one is embedded,
  plugin directories must be per-user locations the user chose. A project folder or the current
  directory must never be on the plugin or `sys.path` search path.
- **Python module** (`src/python/module.cpp`, nanobind): exposes `version`, `normalize_project`
  and `solve`. Input is a JSON string, so it inherits the project-parser findings. It releases
  the GIL only around the solve.

### Exporters and plate writers
- `run_export` (`src/export/exporter.cpp`) accepts plain file names only, rejects duplicates and
  the reserved report name, creates the chosen folder, and writes each file through `.part` and a
  rename.
- `Session::write_redistorted` refuses to write into the render's own folder.
  `Session::write_undistorted_plate` has no such guard, and it writes `<frame name>.exr`, which is
  the plate's own file name when the plate is EXR (SR-02).
- Generated DCC import scripts (`src/export/dcc.cpp` and its emitters) embed numbers (`%.12g`)
  and internal strings only, never text from the project. Keep it that way: a script another artist runs is
  a code-delivery channel.
- The `write` graph node writes to any path given in its parameters (SR-15). Graphs are not
  saved in project files today.

### Desktop file dialogs (`src/app/main_window.cpp`)
- Qt's native dialogs confirm overwrite on save. Folder pickers pass the folder straight to the
  writers, which create it if it is missing.
- Paths cross from `QString` to `std::filesystem::path` through `toStdString()`. That is correct
  on Linux but uses the ANSI code page on Windows (SR-09).
- Long jobs run on a `QThread` without an exception barrier, so any `std::bad_alloc` or uncaught
  library exception ends the process (SR-04).

### Network
- `python tools/hygiene/check_network_calls.py` (run 2026-11-14) **fails**. The only hits are
  `urllib` calls in `tools/data/fetch_zip_members.py:17,28,33`, a developer tool for fetching the
  calibration dataset (SR-10). No C++ source, build file or shipped script reaches the network.
- `docs/privacy.md` lists an opt-in database downloader, but there is no downloader in the tree
  (no `tools/db/download*`, no `db_download*`). When one is written it should meet these rules:
  HTTPS only, a pinned host list, a published checksum or signature for each file, size limits
  enforced while streaming, writes to a staging folder followed by a validated move, and no
  redirects to other schemes. Downloaded YAML is attacker-controlled input to the database
  loader (SR-05).

## Security requirements that follow

1. Every parser bounds depth, element counts, and every integer that becomes a size, an index or
   a loop bound, before it allocates anything. Failures come back as a `Result`, never as a crash.
2. A write never replaces an input file. Output goes only into the chosen folder, under names
   LibreCam builds, through a temp file created with exclusive create, then a rename.
3. Exceptions never cross a thread or Qt slot boundary. Each job and each slot has a catch-all
   that turns a failure into an error message and leaves the session usable.
4. No file the user opens can cause code to be loaded: no plugin search in project or plate
   folders, and no script text taken from data.
5. Network code exists only in the opt-in downloader, and the hygiene check stays green in CI.
