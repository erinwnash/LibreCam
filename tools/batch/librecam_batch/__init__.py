"""Batch tracking helpers for LibreCam: find plates, write run files, run them.

A small stand-alone tool (Python standard library only). The crawler finds image sequences under
a folder; the run-file writer makes the JSON or XML file `librecam batch` reads; the wizard
(`python -m librecam_batch gui`) walks through both with a small window.
"""

__version__ = "0.1.0"

#: The version of the run-file format written (see docs/batch.md).
RUN_FILE_VERSION = 1
