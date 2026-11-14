# Nuke golden scenes

Empty on purpose. For each version in `nuke_versions()` (`librecam/export/nuke.hpp`) the owner puts one
scene saved from that version here as `<version>.nk` (for example `14.0.nk`), containing a Camera node
with an animated solved camera, an Axis or point set, and a lens-distortion setup with an STMap read.
Strip plugin and path lines first; these must be scenes the owner made.

With a golden present, the work is: compare node syntax and knob names with the exporter's output,
fix the differences per version, add a byte-for-byte test, and set `verified = true` for that version.
Until then every version is `unverified` in the code, the export report and `docs/formats/export.md`.
