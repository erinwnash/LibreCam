# Output safety: LibreCam never overwrites data it did not make

Owner's rule (2026-11-21): under no scenario and with no tool may the software overwrite production data. It
may not overwrite an image on disk except one it made itself, it tags the images it writes so it can tell, and it
never writes to any path that is loaded as an input (an open sequence).

This closes SR-02, SR-08, SR-15 and SR-17 of [`review-v1.md`](review-v1.md). The threat model's first asset,
the source plates, is the thing it protects ([`threat-model.md`](threat-model.md)).

## The rules

All file output goes through one module: `src/core/include/librecam/output_guard.hpp`.

1. **Inputs are never written.** Opening a sequence registers every frame path (in `ImageSource`, so the GUI, the
   command line and Python are all covered). A write to one of those paths is refused however it is spelled (case,
   `.` and `..`, a hard link, a link to it). No output image goes into a folder that holds an open sequence.
2. **Nothing that exists is replaced unless LibreCam made it, and it is unchanged:**
   - **Images** carry a tag: `Software = LibreCam <version>` and `librecam:output = LibreCam/<version> type=<stored
     pixel type> size=<w>x<h> sha256=<hash of the stored pixels>`. Before a file is replaced, the tag is read and the
     pixels are hashed again. A file with no tag, a different tag, or pixels that no longer match (a comp that
     re-rendered the picture and kept our metadata) is left alone. Formats that cannot be verified (JPEG and other
     lossy formats; TIFF and DPX drop custom metadata) are written when new and never replaced.
     An EXR with a lossy compression (DWAA, DWAB, B44, PXR24) is hashed as it decodes: the pixels are encoded once
     into a probe file, read back and hashed, and the real file (the same encoder, the same input) holds those
     values, so it is checked and replaced like any other EXR. The undistorted plate's disk cache uses DWAA.
   - **Exports** (scripts, CSV, JSON, STMaps) sit in a folder with `.librecam_manifest.json`: what LibreCam wrote
     there and the SHA-256 of each file. A file is replaced only if it is listed and still unchanged. Every file is
     checked before any is written, so an export is all or nothing.
   - **Projects and profiles** are self-describing: an existing file is replaced only if it parses as that kind of
     LibreCam file (a project has `schema_version` and `camera`, and so on). A `.bak` or other file of anyone else's
     with the same name is left alone and the status line says no backup was made.
3. **A link or a folder is never the target.**
4. **Writes are atomic.** A temporary file is written beside the target, then committed: a new file with a move
   that fails if the target has appeared meanwhile, a replacement only after the check above was repeated. A
   refused write leaves no temporary file.
5. **Deletes follow the same rules** (`remove_own_file`): only a file the guard can show is ours, never an input.

Files in the application's own places (settings, keymap, caches, autosaves, the console's temporary script) are
`kAppOwned`: rules 1 and 3 and the atomic write, nothing more.

## What the user will notice

- **An export into a folder from an older version is refused** the first time, because the folder has no manifest:
  LibreCam cannot show it wrote those files. Export to a new folder, or move the old files away.
- **A hand-edited export file is never replaced.** Edit a copy, or export to a new folder.
- **Output images cannot go beside the footage.** Pick another folder; the message says so.
- A project saved over a file that is not a LibreCam project is refused with the reason.

## How it stays true

`tests/core/output_audit_test.cpp` reads the sources and fails, naming file and line, if any file outside the
allow-list uses a raw write, move or delete (`ofstream`, `fopen`, `OIIO::ImageOutput`, `filesystem::rename/remove`,
`QFile::remove`, `QImageWriter`, ...). The allow-list is two files:

| File | Why it may touch the disk directly |
|---|---|
| `src/core/output_guard.cpp` | It is the guard: every write ends here. |
| `src/app/crash_report.cpp` | Writes one fixed file (`librecam-crash.txt`) beside the executable from inside an exception filter, where nothing may allocate or take a lock. It cannot call the guard. |

Adding a writer anywhere else fails the test until it goes through the guard. `tests/core/output_guard_test.cpp`
tests the guard itself: inputs in every spelling, untagged and tampered images, links, all-or-nothing exports,
removal, and no temporary files left behind.

## Limits, said plainly

- **Python scripts run with the user's own rights.** A script in the console is a separate Python process; the
  app cannot police arbitrary Python. The LibreCam API it calls (`Session.save`, `Session.export`, the graph
  `write` node) is guarded.
- **The developer tools under `tools/`** (gates, benchmarks, data fetching, the batch job-file helper) are scripts
  that write reports to folders their user names. They are not the application and are not covered.
- **Files read through `read_image_file`** (a grid image, a render to redistort, an STMap) are not registered as
  inputs for their lifetime; only opened sequences are. Overwriting any of them still needs our tag, so an image
  LibreCam did not make is refused anyway.
- **Hard links** to an input are caught when the target exists. A race (a file appearing between the check and the
  commit) is closed for new files by the no-replace move; replacing a file repeats the check immediately before
  the move, but cannot make it atomic with the move.
- **Tags prove origin, not intent.** An image of ours that the user wants to keep as a deliverable is still
  replaceable by LibreCam while it is unchanged. Move it out of the output folder.
- **Older projects and exports** written before this rule have no manifest or tag; see above.
