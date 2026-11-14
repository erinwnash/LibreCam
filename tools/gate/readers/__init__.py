"""Independent readers for the S15 export gate.

Each reader opens an exporter's output with its own parser and compares the camera path and points to
the truth file. They do not import anything from LibreCam: if our writer and our reader shared a
mistake, a test that used both would never see it.
"""
