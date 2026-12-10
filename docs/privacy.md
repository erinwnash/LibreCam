# Privacy and telemetry

**LibreCam collects nothing and sends nothing.** It has no telemetry, no analytics, no crash
upload, no update check, no licence server and no account. Out of the box it makes no network
connection at all.

## What stays on your machine

Everything LibreCam writes goes to places you can see:

- your **project files** (tracks, solved cameras, lens settings) where you save them;
- your **settings** (recent files, shortcuts, view and export choices) in one INI file: `%APPDATA%\LibreCam\LibreCam.ini` on Windows, `$XDG_CONFIG_HOME/LibreCam/LibreCam.ini` (usually `~/.config/LibreCam/LibreCam.ini`) on Linux.
  Nothing is written to the Windows registry;
- **autosave and recovery files** next to the project or in the user cache folder, so a crash does
  not lose work;
- the **proxy and image cache** in the user cache folder (`DiskCache`), a copy of derived pixels
  that you can delete at any time;
- the **lens and sensor database cache** (an SQLite file rebuilt from the YAML files, safe to
  delete);
- **logs and solve logs**, written locally, which can name files you opened;
- a **crash trace** after a crash (`librecam-crash.txt`: next to the program on Windows, in
  `~/Library/Caches/LibreCam/` on macOS, in `$XDG_CACHE_HOME/LibreCam/` or `~/.cache/LibreCam/` on Linux): function
  and module names, read and removed on the next start;
- the **recent actions** the window keeps in memory for a problem report (what it did, with counts and times, never
  names or paths); they are never written unless you make a report.

**Problem reports** (Help > Report a Problem) are files you make, read and send yourself. They hold no pixels and no
names or paths; what they hold is listed in `docs/report/README.md`.

None of these is read by anyone else unless you send it. Files you share (calibration profiles,
export reports, regression cases) are made by tools that strip paths and names by default; read
them before you share them.

## What may use the network, and only if you ask

| Feature | When | What it sends | What it receives |
|---|---|---|---|
| **Database downloader** (lens and sensor records) | only when you run it | the request for the files, as any download does (your address is visible to the server) and nothing else: no project data, no identifiers, no usage | the database files |
| **Live connection** (Scripts > Live Connection) | only while you have it turned on | nothing leaves the computer: it listens on 127.0.0.1 for scripts and AI assistants on this computer (`docs/live/README.md`), each of which must present a token kept in a file only your account can read | the calls those programs make; they can read and change the open project as the menus can |
| **Track with RoMaV2** (switched off in current packages; RoMaV2 is your own install, not part of LibreCam) | the first time RoMaV2 runs in your Python, by RoMaV2 and PyTorch, not by LibreCam | download requests to GitHub for the RoMaV2 weights and the DINOv3 model code, as any download does; your frames never leave the machine (LibreCam hands them to the local Python process over a pipe) | the weights and code, kept in your PyTorch cache |

A developer tool, `tools/data/fetch_zip_members.py`, downloads parts of a research data archive over
https when a developer runs it by hand to prepare test data. It is not part of the program and is not
installed or shipped.

That is the whole list. The downloader is separate from the rest of the program, opt-in, and
off until you use it. The live connection makes no outgoing connection and accepts none from other
computers, and it is off until you turn it on (again each time LibreCam starts). If you use neither,
LibreCam never connects to anything. An AI assistant you connect may send what it reads to its own
service; that is the assistant's doing, under its terms, not LibreCam's.

Submitting lens data to the community database is **manual**: you make an anonymised file, check it
yourself and open a pull request. Nothing is uploaded by the program
(`docs/community/contributing-lens-data.md`).

## Things outside LibreCam's control

- **Plugins** are code you install (Python panels, nodes, exporters). A plugin can do anything
  Python can, including use the network. LibreCam does not sandbox plugins; install only code you
  trust. Plugin errors are contained, but containment is not a security boundary.
- **Your platform** may collect things on its own (an operating system's crash reports, a file
  manager's thumbnails). That is not LibreCam.
- **Third-party libraries** are listed in `THIRD_PARTY_NOTICES.md`. None of them is used for network
  access, and the check below would catch a new one that is.

## How this is checked

`python tools/hygiene/check_network_calls.py` scans every tracked source, build and script file for
the usual ways to reach the network (HTTP and socket libraries, Qt's network module, `curl` and
`wget`, configure-time downloads) and fails on any hit outside the database downloader and the live connection. It runs in
the test suite. It is a search, not a proof: it cannot see a call assembled from strings, so it is a
net under review, not a replacement for it. Anyone who adds a feature that needs the network must
add it here, to the table above, as opt-in, before it merges.

If you find LibreCam making a connection that is not described on this page, that is a bug: please
report it.
