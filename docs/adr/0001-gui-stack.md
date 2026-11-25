# ADR 0001: GUI Application Framework and Viewport Stack

Status: **Accepted** (2026-11-10; evidence: spikes 02A and 02B).

## Context

LibreCam requires a professional, extensible desktop GUI that matches the workflow and visual polish of
established VFX/match-move applications (Section 4 of the LibreCam design doc). Key requirements include:
* **Pane / Workspace System:** Split, tab, and float panels (viewer, timeline, properties, tracker list,
  deviation browser, 3D point cloud, script console).
* **High-Performance Viewport:** 4K float plate pan/zoom with 10,000+ composited interactive overlay markers
  running at 60+ fps.
* **Extensibility:** User-defined panels, tool overlays, and node graphs scripted in Python.
* **Aesthetic Polish:** Calm, low-chroma dark theme with clean typography and zero visual clutter.

Two main architectural directions were evaluated:
1. **Immediate Mode (Dear ImGui):** Lightweight and trivial to embed in custom OpenGL/Vulkan renderers, but
   lacks built-in multi-window docking, native OS accessibility, complex table widgets, rich text editing, and
   makes the Nuke-like pane and workspace goals significantly more laborious to build and theme.
2. **Retained Mode (Qt 6 / PySide6):** Industry standard in VFX (VFX Reference Platform). Out-of-the-box support
   for docking, rich controls, high-DPI scaling, and native Python bindings (PySide6).

## Evidence from Spikes

1. **Spike 02A (a throwaway prototype, since removed):**
   * Confirmed that Qt 6 `QMainWindow` and `QDockWidget` handle nested docks, tabbed panels, floating windows,
     and splitters without external C++ dependencies.
   * Full workspace layouts serialize to and deserialize from clean JSON structures (`workspace_layout.json`).
   * The Fusion style styled with a dark palette satisfies the aesthetic guidelines.
2. **Spike 02B (a throwaway prototype, since removed):**
   * A 4K RGB float texture with pan/zoom and 10,000 composited vector markers (points, search boxes, and
     residual error vectors) rendered in ~4.8 ms per frame (>200 fps) on discrete GPU, easily exceeding the
     60 fps interactive requirement.

## Decision

1. **Adopt Qt 6 (Widgets + OpenGL/QRhi)** for the LibreCam desktop application shell and viewport.
2. **Docking:** Use Qt 6's native `QDockWidget` / `QMainWindow` pane management, with workspace layouts
   persisted in JSON.
3. **Python Extensibility:** Use **PySide6** (LGPL v3) for user-authored Python panels and script editors,
   ensuring the GUI has no capability that the Python API lacks.
4. **Node Graph:** For processing pipelines (undistort, proxies, export), use a lightweight, permissive C++/Python
   node editor (e.g. NodeEditor / QNodesEditor, MIT).

## Licence Compliance & Third-Party Table

| Component | Library | Licence | Compliance Strategy |
|---|---|---|---|
| Application Framework | Qt 6 (Core, Gui, Widgets, OpenGLWidgets) | **LGPL v3** | Dynamically linked; user can swap Qt DLLs/so; notices in `THIRD_PARTY_NOTICES.md`. |
| Python UI Bindings | PySide6 | **LGPL v3** | Dynamically linked Python package installed via PyPI; clean module boundary. |
| Viewport Graphics | OpenGL / QRhi | Hardware API / MIT | Standard platform graphics context. |
| Node Graph Editor | QNodesEditor or equivalent | **MIT** | Bundled / included with licence attribution. |

*Note on LGPL v3 compliance:* LibreCam core (`librecam_core`) remains Apache-2.0 with zero UI dependencies.
The GUI executable (`librecam-gui`) links dynamically against Qt shared libraries. No proprietary or closed-source
tivoization applies.

## Consequences

* **Pros:** Faster time-to-market for complex VFX UI panels; full adherence to the VFX Reference Platform; native
  OS integration across Windows and Linux; seamless Python scripting via PySide6.
* **Cons:** Larger installation footprint than an immediate-mode GUI; requires dynamic linking discipline to maintain
  LGPL v3 compliance.
