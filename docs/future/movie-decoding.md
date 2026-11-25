# Movie decoding and preview-movie encoding

Part of the future roadmap (`docs/future-roadmap.md`). Not scheduled.
Depends on the image source.

## Goal
Read common movie containers and codecs through the same `ImageSource` interface as image sequences, and
encode a preview movie for 10K. Tabled: most tracking is done on frames, so the first build alpha takes
image sequences only.

## Requirements
1. FFmpeg from vcpkg with GPL and nonfree features off (LGPL only), linked dynamically; notices shipped.
   Owner sign-off recorded in `THIRD_PARTY_NOTICES.md` (2026-11-11).
2. Frame-accurate random access (seek to a keyframe, decode forward) behind the existing LRU cache; the
   frame numbers match the container's timecode when it has one.
3. Variable frame rate and dropped frames are reported, not silently re-timed.
4. Fixtures are generated at test time (encode a few frames); no binaries committed.
5. Remove the "movie files are refused" path in `open_image_source` and extend the CLI to take a movie.

## Verify
- `ctest --preset linux-debug -R image_source` passes; `clang-format` and `clang-tidy` clean on touched files
