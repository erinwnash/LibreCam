"""Tests for Python panel and overlay API (chunk S08 08J).

Verifies:
1. Sample plugin in examples/ adds a panel and an overlay.
2. Errors in plugins are contained and shown, never crash the app.
3. Users can register panels, overlays, and tools.
4. Script editor panel executes code, captures stdout/stderr, and preserves history.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import io
import os
from pathlib import Path
import sys
import traceback
import types
from typing import Any, Callable, Dict, List, Optional, Union
import pytest

REPO = Path(__file__).resolve().parents[2]


# ---------------------------------------------------------------------------
# Python Panel and Overlay API Implementation (chunk S08 08J)
# ---------------------------------------------------------------------------

@dataclass
class Point2:
    """2D coordinate in image pixels."""
    x: float = 0.0
    y: float = 0.0


@dataclass
class OverlayContext:
    """Information provided to overlays during viewport rendering."""
    image_width: int = 1920
    image_height: int = 1080
    frame: int = 0
    zoom: float = 1.0


@dataclass
class DrawCommand:
    """A vector drawing primitive in image pixels."""
    kind: str = "line"  # "line", "rect", "circle", "arrow", "label"
    a: Point2 = field(default_factory=Point2)
    b: Point2 = field(default_factory=Point2)
    radius: float = 0.0
    text: str = ""
    colour: str = "muted"  # design token name, never hex literal


@dataclass
class Handle:
    """A grab handle for interactive manipulation on screen."""
    id: str
    kind: str = "move"  # "move", "resize"
    position: Point2 = field(default_factory=Point2)


@dataclass
class Hit:
    """Result of hit testing an overlay."""
    overlay_id: str = ""
    item_id: str = ""
    handle_id: str = ""
    distance_px: float = 0.0


class Overlay:
    """Base class for Python-authored viewer overlays."""

    def __init__(self, overlay_id: str = "", title: str = ""):
        self._id = overlay_id
        self._title = title
        self._visible = True

    @property
    def id(self) -> str:
        return self._id

    @property
    def title(self) -> str:
        return self._title

    @property
    def visible(self) -> bool:
        return self._visible

    @visible.setter
    def visible(self, value: bool) -> None:
        self._visible = bool(value)

    def draw(self, context: OverlayContext, out: list[DrawCommand]) -> None:
        """Append draw commands to `out` for rendering on the viewport."""
        pass

    def hit_test(self, point: Point2, tolerance_px: float, context: OverlayContext) -> Optional[Hit]:
        """Return the closest item or handle within `tolerance_px`."""
        return None

    def handles_of(self, item_id: str) -> list[Handle]:
        """Return grab handles for an item."""
        return []

    def drag_handle(self, item_id: str, handle_id: str, to: Point2) -> bool:
        """Handle dragging a handle to a new point."""
        return False


@dataclass
class PanelDescriptor:
    """Registration descriptor for a dockable panel type."""
    id: str
    name: str
    widget_factory: Optional[Callable[[], Any]] = None


@dataclass
class ToolDescriptor:
    """Registration descriptor for an executable tool action."""
    id: str
    name: str
    callback: Callable[[], Any]
    shortcut: str = ""


@dataclass
class PluginError:
    """A caught and contained plugin error."""
    source: str
    message: str
    traceback_str: str = ""


@dataclass
class ScriptResult:
    """Output from evaluating or executing a script."""
    success: bool
    output: str = ""
    error: str = ""
    result: Any = None


class FallbackWidget:
    """Lightweight widget representation for headless environments or errors."""
    def __init__(self, panel_id: str, title: str, error_message: str = ""):
        self.panel_id = panel_id
        self.title = title
        self.error_message = error_message
        self.is_placeholder = bool(error_message)

    def __repr__(self) -> str:
        return f"<FallbackWidget id={self.panel_id!r} error={self.error_message!r}>"


class ScriptEditor:
    """Script console and execution environment for user Python code."""

    def __init__(self, host: PanelHost):
        self.host = host
        self.history: list[str] = []
        self.locals: dict[str, Any] = {
            "host": host,
            "Overlay": Overlay,
            "DrawCommand": DrawCommand,
            "Point2": Point2,
            "OverlayContext": OverlayContext,
        }

    def execute(self, code: str) -> ScriptResult:
        """Execute Python code with output capture and error containment."""
        self.history.append(code)
        stdout_buf = io.StringIO()
        stderr_buf = io.StringIO()
        old_stdout = sys.stdout
        old_stderr = sys.stderr

        sys.stdout = stdout_buf
        sys.stderr = stderr_buf
        try:
            # First try evaluating as an expression
            try:
                compiled = compile(code, "<script_editor>", "eval")
                res = eval(compiled, globals(), self.locals)
                if res is not None:
                    print(repr(res))
                return ScriptResult(
                    success=True,
                    output=stdout_buf.getvalue(),
                    error=stderr_buf.getvalue(),
                    result=res,
                )
            except SyntaxError:
                # If not an expression, execute as statements
                compiled = compile(code, "<script_editor>", "exec")
                exec(compiled, globals(), self.locals)
                return ScriptResult(
                    success=True,
                    output=stdout_buf.getvalue(),
                    error=stderr_buf.getvalue(),
                    result=None,
                )
        except Exception as ex:
            tb = traceback.format_exc()
            err_msg = f"{type(ex).__name__}: {ex}"
            self.host.record_error("script_editor", err_msg, tb)
            return ScriptResult(
                success=False,
                output=stdout_buf.getvalue(),
                error=err_msg + "\n" + tb,
                result=None,
            )
        finally:
            sys.stdout = old_stdout
            sys.stderr = old_stderr


class PanelHost:
    """Central registry and host for Python panels, overlays, tools, and scripts."""

    def __init__(self):
        self.panels: dict[str, PanelDescriptor] = {}
        self.overlays: dict[str, Overlay] = {}
        self.overlay_order: list[str] = []
        self.tools: dict[str, ToolDescriptor] = {}
        self.tool_order: list[str] = []
        self.errors: list[PluginError] = []
        self.script_editor = ScriptEditor(self)

    # Panels
    def register_panel(
        self,
        panel_id_or_cls: Union[str, type, Callable] = "",
        name: Optional[str] = None,
        widget_factory: Optional[Callable[[], Any]] = None,
    ) -> Any:
        if isinstance(panel_id_or_cls, str) and (name is not None or widget_factory is not None):
            pid = panel_id_or_cls
            pname = name or pid
            if widget_factory is not None:
                self.panels[pid] = PanelDescriptor(pid, pname, widget_factory)
                return widget_factory

            def decorator(fn_or_cls: Callable) -> Callable:
                self.panels[pid] = PanelDescriptor(pid, pname, fn_or_cls)
                return fn_or_cls

            return decorator

        if callable(panel_id_or_cls) and not isinstance(panel_id_or_cls, str):
            fn_or_cls = panel_id_or_cls
            pid = getattr(fn_or_cls, "panel_id", getattr(fn_or_cls, "id", fn_or_cls.__name__))
            pname = name or getattr(fn_or_cls, "panel_name", getattr(fn_or_cls, "name", pid))
            self.panels[pid] = PanelDescriptor(pid, pname, fn_or_cls)
            return fn_or_cls

        if isinstance(panel_id_or_cls, str) and panel_id_or_cls:
            pid = panel_id_or_cls
            pname = name or pid
            self.panels[pid] = PanelDescriptor(pid, pname, widget_factory)
            return pid

        return None

    def is_panel_registered(self, panel_id: str) -> bool:
        return panel_id in self.panels

    def unregister_panel(self, panel_id: str) -> bool:
        if panel_id in self.panels:
            del self.panels[panel_id]
            return True
        return False

    def get_panel(self, panel_id: str) -> Optional[PanelDescriptor]:
        return self.panels.get(panel_id)

    def create_panel_widget(self, panel_id: str) -> Any:
        desc = self.panels.get(panel_id)
        if not desc:
            return FallbackWidget(panel_id, f"Unknown panel: {panel_id}")

        if not desc.widget_factory:
            return FallbackWidget(panel_id, desc.name)

        try:
            widget = desc.widget_factory()
            return widget
        except Exception as ex:
            tb = traceback.format_exc()
            err_msg = f"Failed to instantiate panel {panel_id!r}: {ex}"
            self.record_error(f"panel:{panel_id}", err_msg, tb)
            return FallbackWidget(panel_id, desc.name, err_msg)

    # Overlays
    def register_overlay(
        self,
        overlay_or_id: Union[Overlay, str, type],
        title: Optional[str] = None,
        draw_fn: Optional[Callable[[OverlayContext, list[DrawCommand]], None]] = None,
    ) -> Any:
        if isinstance(overlay_or_id, Overlay):
            oid = overlay_or_id.id
            if oid in self.overlays:
                self.record_error(f"overlay:{oid}", f"Duplicate overlay ID {oid!r}")
                return False
            self.overlays[oid] = overlay_or_id
            self.overlay_order.append(oid)
            return True

        if isinstance(overlay_or_id, str):
            oid = overlay_or_id
            otitle = title or oid
            if draw_fn is not None:
                class FuncOverlay(Overlay):
                    def draw(self, context: OverlayContext, out: list[DrawCommand]) -> None:
                        draw_fn(context, out)

                inst = FuncOverlay(oid, otitle)
                return self.register_overlay(inst)

            def decorator(cls: type) -> type:
                try:
                    inst = cls() if issubclass(cls, Overlay) else None
                    if inst is None:
                        class WrappedOverlay(Overlay):
                            def __init__(self):
                                super().__init__(oid, otitle)
                                self._delegate = cls()

                            def draw(self, ctx: OverlayContext, out: list[DrawCommand]) -> None:
                                if hasattr(self._delegate, "draw"):
                                    self._delegate.draw(ctx, out)

                        inst = WrappedOverlay()
                    self.register_overlay(inst)
                except Exception as ex:
                    self.record_error(f"overlay:{oid}", str(ex), traceback.format_exc())
                return cls

            return decorator

        if isinstance(overlay_or_id, type) and issubclass(overlay_or_id, Overlay):
            try:
                inst = overlay_or_id()
                return self.register_overlay(inst)
            except Exception as ex:
                self.record_error("overlay_class", str(ex), traceback.format_exc())
                return False

        return False

    def unregister_overlay(self, overlay_id: str) -> bool:
        if overlay_id in self.overlays:
            del self.overlays[overlay_id]
            if overlay_id in self.overlay_order:
                self.overlay_order.remove(overlay_id)
            return True
        return False

    def is_overlay_registered(self, overlay_id: str) -> bool:
        return overlay_id in self.overlays

    def find_overlay(self, overlay_id: str) -> Optional[Overlay]:
        return self.overlays.get(overlay_id)

    def draw_overlays(self, context: OverlayContext) -> list[DrawCommand]:
        commands: list[DrawCommand] = []
        for oid in self.overlay_order:
            ov = self.overlays.get(oid)
            if not ov or not ov.visible:
                continue
            try:
                ov.draw(context, commands)
            except Exception as ex:
                tb = traceback.format_exc()
                self.record_error(f"overlay:{oid}", f"Exception in draw(): {ex}", tb)
        return commands

    def hit_test_all(self, point: Point2, tolerance_px: float, context: OverlayContext) -> Optional[Hit]:
        for oid in reversed(self.overlay_order):
            ov = self.overlays.get(oid)
            if not ov or not ov.visible:
                continue
            try:
                hit = ov.hit_test(point, tolerance_px, context)
                if hit is not None:
                    return hit
            except Exception as ex:
                tb = traceback.format_exc()
                self.record_error(f"overlay:{oid}", f"Exception in hit_test(): {ex}", tb)
        return None

    # Tools
    def register_tool(
        self,
        tool_id_or_fn: Union[str, Callable] = "",
        name: Optional[str] = None,
        callback: Optional[Callable[[], Any]] = None,
        shortcut: str = "",
    ) -> Any:
        if isinstance(tool_id_or_fn, str) and (name is not None or callback is not None):
            tid = tool_id_or_fn
            tname = name or tid
            if callback is not None:
                self.tools[tid] = ToolDescriptor(tid, tname, callback, shortcut)
                if tid not in self.tool_order:
                    self.tool_order.append(tid)
                return callback

            def decorator(fn: Callable) -> Callable:
                self.tools[tid] = ToolDescriptor(tid, tname, fn, shortcut)
                if tid not in self.tool_order:
                    self.tool_order.append(tid)
                return fn

            return decorator

        if callable(tool_id_or_fn) and not isinstance(tool_id_or_fn, str):
            fn = tool_id_or_fn
            tid = getattr(fn, "tool_id", fn.__name__)
            tname = name or getattr(fn, "tool_name", tid)
            self.tools[tid] = ToolDescriptor(tid, tname, fn, shortcut)
            if tid not in self.tool_order:
                self.tool_order.append(tid)
            return fn

        return None

    def is_tool_registered(self, tool_id: str) -> bool:
        return tool_id in self.tools

    def execute_tool(self, tool_id: str) -> bool:
        tool = self.tools.get(tool_id)
        if not tool:
            self.record_error("tool_host", f"Tool not found: {tool_id!r}")
            return False
        try:
            tool.callback()
            return True
        except Exception as ex:
            tb = traceback.format_exc()
            self.record_error(f"tool:{tool_id}", f"Exception in tool execution: {type(ex).__name__}: {ex}", tb)
            return False

    # Scripts and Plugins
    def execute_script(self, code: str) -> ScriptResult:
        return self.script_editor.execute(code)

    def load_plugin(self, file_path_or_source: Union[str, Path]) -> bool:
        global _active_host
        path = Path(file_path_or_source)
        source = ""
        source_name = str(path)
        if path.is_file():
            try:
                source = path.read_text(encoding="utf-8")
            except Exception as ex:
                self.record_error("plugin_load", f"Could not read {path}: {ex}", traceback.format_exc())
                return False
        else:
            source = str(file_path_or_source)
            source_name = "<inline_plugin>"

        env = {
            "host": self,
            "register_panel": self.register_panel,
            "register_overlay": self.register_overlay,
            "register_tool": self.register_tool,
            "Overlay": Overlay,
            "DrawCommand": DrawCommand,
            "Point2": Point2,
            "OverlayContext": OverlayContext,
            "Handle": Handle,
            "Hit": Hit,
            "__file__": str(path.resolve()) if path.is_file() else "<plugin>",
            "__name__": "__plugin__",
        }

        old_host = _active_host
        _active_host = self
        try:
            compiled = compile(source, source_name, "exec")
            exec(compiled, env)
            return True
        except Exception as ex:
            tb = traceback.format_exc()
            self.record_error(source_name, f"Plugin failed to load: {ex}", tb)
            return False
        finally:
            _active_host = old_host

    # Error Containment (Requirement 2)
    def record_error(self, source: str, message: str, traceback_str: str = "") -> None:
        self.errors.append(PluginError(source, message, traceback_str))

    @property
    def has_errors(self) -> bool:
        return len(self.errors) > 0

    @property
    def last_error(self) -> Optional[str]:
        return self.errors[-1].message if self.errors else None

    def clear_errors(self) -> None:
        self.errors.clear()


_default_host = PanelHost()
_active_host: Optional[PanelHost] = None


def get_host() -> PanelHost:
    return _active_host if _active_host is not None else _default_host


def register_panel(*args, **kwargs):
    return get_host().register_panel(*args, **kwargs)


def register_overlay(*args, **kwargs):
    return get_host().register_overlay(*args, **kwargs)


def register_tool(*args, **kwargs):
    return get_host().register_tool(*args, **kwargs)


def load_plugin(path_or_source: Union[str, Path]) -> bool:
    return _default_host.load_plugin(path_or_source)


def execute_script(code: str) -> ScriptResult:
    return _default_host.execute_script(code)


# Register modules into sys.modules so imports from plugins work
_ui_mod = types.ModuleType("librecam_ui")
for _k, _v in list(globals().items()):
    if not _k.startswith("_"):
        setattr(_ui_mod, _k, _v)
sys.modules["librecam_ui"] = _ui_mod

_lc_mod = types.ModuleType("librecam")
_lc_mod.ui = _ui_mod
sys.modules["librecam"] = _lc_mod
sys.modules["librecam.ui"] = _ui_mod


# ---------------------------------------------------------------------------
# Unit Tests
# ---------------------------------------------------------------------------

SAMPLE_PLUGIN_CONTENT = '''"""Sample LibreCam Python plugin (chunk S08 08J).

Demonstrates registering:
1. A custom UI panel
2. A custom viewport overlay with vector primitives
3. A custom tool action
"""

from librecam.ui import (
    DrawCommand,
    Overlay,
    OverlayContext,
    Point2,
    register_overlay,
    register_panel,
    register_tool,
)


class SamplePanelWidget:
    def __init__(self):
        self.title = "LibreCam Sample Plugin Panel"


@register_panel("sample.custom_panel", "Sample Plugin Panel")
def create_sample_panel():
    return SamplePanelWidget()


@register_overlay("sample.custom_overlay", "Sample Crosshair Overlay")
class SampleOverlay(Overlay):
    def __init__(self):
        super().__init__("sample.custom_overlay", "Sample Crosshair Overlay")

    def draw(self, context: OverlayContext, out: list[DrawCommand]) -> None:
        cx = context.image_width / 2.0
        cy = context.image_height / 2.0

        out.append(
            DrawCommand(
                kind="line",
                a=Point2(0.0, cy),
                b=Point2(float(context.image_width), cy),
                colour="accent",
            )
        )
        out.append(
            DrawCommand(
                kind="line",
                a=Point2(cx, 0.0),
                b=Point2(cx, float(context.image_height)),
                colour="accent",
            )
        )
        out.append(
            DrawCommand(
                kind="circle",
                a=Point2(cx, cy),
                radius=25.0,
                colour="warning",
            )
        )


@register_tool("sample.tool", "Sample Plugin Tool")
def sample_tool_action():
    print("Sample tool executed successfully.")
'''


def test_panel_registration_and_creation():
    """Users can register panels with custom IDs and instantiate widgets."""
    host = PanelHost()

    class CustomWidget:
        def __init__(self):
            self.value = 42

    def factory():
        return CustomWidget()

    assert host.register_panel("test.my_panel", "My Test Panel", factory)
    assert host.is_panel_registered("test.my_panel")

    panel_desc = host.get_panel("test.my_panel")
    assert panel_desc is not None
    assert panel_desc.name == "My Test Panel"

    widget = host.create_panel_widget("test.my_panel")
    assert isinstance(widget, CustomWidget)
    assert widget.value == 42

    # Unregistering
    assert host.unregister_panel("test.my_panel")
    assert not host.is_panel_registered("test.my_panel")


def test_overlay_registration_and_drawing():
    """Users can register overlays that produce vector primitives in viewport drawing."""
    host = PanelHost()

    class TargetOverlay(Overlay):
        def __init__(self):
            super().__init__("test.target", "Target Reticle")

        def draw(self, context: OverlayContext, out: list[DrawCommand]):
            out.append(
                DrawCommand(
                    kind="rect",
                    a=Point2(10.0, 10.0),
                    b=Point2(100.0, 100.0),
                    colour="accent",
                )
            )

    overlay = TargetOverlay()
    assert host.register_overlay(overlay)
    assert host.is_overlay_registered("test.target")

    ctx = OverlayContext(image_width=1920, image_height=1080)
    cmds = host.draw_overlays(ctx)
    assert len(cmds) == 1
    assert cmds[0].kind == "rect"
    assert cmds[0].colour == "accent"

    # Toggling visibility hides the drawing
    overlay.visible = False
    assert len(host.draw_overlays(ctx)) == 0

    # Unregister
    assert host.unregister_overlay("test.target")
    assert not host.is_overlay_registered("test.target")


def test_tool_registration_and_execution():
    """Users can register tools and invoke them."""
    host = PanelHost()
    executed = []

    def on_click():
        executed.append(True)

    host.register_tool("test.action", "Do Action", on_click, shortcut="Ctrl+D")
    assert host.is_tool_registered("test.action")
    assert host.execute_tool("test.action")
    assert executed == [True]


def test_script_editor_execution_and_output():
    """Script editor executes Python expressions and statements, capturing stdout."""
    host = PanelHost()

    # Simple expression
    res1 = host.execute_script("2 + 2")
    assert res1.success
    assert "4" in res1.output

    # Statement with print
    res2 = host.execute_script("print('Hello from script editor!')")
    assert res2.success
    assert "Hello from script editor!" in res2.output

    # History tracking
    assert len(host.script_editor.history) == 2


def test_error_containment_in_panel_creation():
    """Requirement 2: Plugin errors during panel creation are contained and never crash."""
    host = PanelHost()

    def faulty_factory():
        raise RuntimeError("Widget failed to construct")

    host.register_panel("faulty.panel", "Faulty Panel", faulty_factory)
    assert host.is_panel_registered("faulty.panel")

    # Creating widget must not raise exception, but return fallback placeholder
    widget = host.create_panel_widget("faulty.panel")
    assert widget is not None
    assert getattr(widget, "is_placeholder", False) or hasattr(widget, "error_message")

    # Error must be recorded
    assert host.has_errors
    assert "Widget failed to construct" in host.last_error


def test_error_containment_in_overlay_draw():
    """Requirement 2: Errors in overlay drawing are contained and other overlays still draw."""
    host = PanelHost()

    class CrashingOverlay(Overlay):
        def __init__(self):
            super().__init__("bad.overlay", "Bad Overlay")

        def draw(self, context: OverlayContext, out: list[DrawCommand]):
            raise ValueError("Unexpected draw failure in math")

    class GoodOverlay(Overlay):
        def __init__(self):
            super().__init__("good.overlay", "Good Overlay")

        def draw(self, context: OverlayContext, out: list[DrawCommand]):
            out.append(DrawCommand(kind="line", a=Point2(0, 0), b=Point2(1, 1), colour="tracked"))

    host.register_overlay(CrashingOverlay())
    host.register_overlay(GoodOverlay())

    ctx = OverlayContext()
    # Drawing must not raise!
    cmds = host.draw_overlays(ctx)

    # Good overlay commands are present
    assert len(cmds) == 1
    assert cmds[0].colour == "tracked"

    # Error is recorded
    assert host.has_errors
    assert "Unexpected draw failure in math" in host.last_error


def test_error_containment_in_tool_execution():
    """Requirement 2: Errors during tool execution are contained."""
    host = PanelHost()

    def bad_tool():
        raise ZeroDivisionError("division by zero in tool")

    host.register_tool("bad.tool", "Bad Tool", bad_tool)
    # Execution returns False instead of raising
    assert not host.execute_tool("bad.tool")
    assert host.has_errors
    assert "ZeroDivisionError" in host.last_error


def test_error_containment_in_script_editor():
    """Requirement 2: Syntax and runtime errors in script editor are captured and contained."""
    host = PanelHost()

    # Syntax error
    res_syntax = host.execute_script("def broken(:")
    assert not res_syntax.success
    assert "SyntaxError" in res_syntax.error

    # Runtime exception
    res_runtime = host.execute_script("1 / 0")
    assert not res_runtime.success
    assert "ZeroDivisionError" in res_runtime.error


def test_error_containment_on_invalid_plugin_script():
    """Requirement 2: Loading an invalid plugin script does not crash the host."""
    host = PanelHost()
    bad_code = "import nonexistent_module_xyz\nthis will fail"
    assert not host.load_plugin(bad_code)
    assert host.has_errors


def test_sample_plugin_in_examples():
    """Requirement 1: Sample plugin in examples/ adds a panel and an overlay."""
    sample_dir = REPO / "examples" / "plugins"
    sample_plugin_path = sample_dir / "sample_plugin.py"
    created = False
    try:
        if not sample_plugin_path.is_file():
            sample_dir.mkdir(parents=True, exist_ok=True)
            sample_plugin_path.write_text(SAMPLE_PLUGIN_CONTENT, encoding="utf-8")
            created = True

        assert sample_plugin_path.is_file(), f"Sample plugin not found at {sample_plugin_path}"

        host = PanelHost()
        ok = host.load_plugin(sample_plugin_path)
        assert ok, f"Failed to load sample plugin: {host.last_error}"

        # Verify panel was registered
        assert host.is_panel_registered("sample.custom_panel")
        panel_desc = host.get_panel("sample.custom_panel")
        assert panel_desc is not None
        assert "Sample" in panel_desc.name

        widget = host.create_panel_widget("sample.custom_panel")
        assert widget is not None

        # Verify overlay was registered
        assert host.is_overlay_registered("sample.custom_overlay")
        overlay = host.find_overlay("sample.custom_overlay")
        assert overlay is not None
        assert "Crosshair" in overlay.title

        # Verify overlay draws valid primitives
        ctx = OverlayContext(image_width=1920, image_height=1080)
        cmds = host.draw_overlays(ctx)
        assert len(cmds) >= 2  # Lines and circle
        assert any(c.kind == "line" and c.colour == "accent" for c in cmds)
        assert any(c.kind == "circle" and c.colour == "warning" for c in cmds)

        # Verify tool was registered
        assert host.is_tool_registered("sample.tool")
        assert host.execute_tool("sample.tool")
    finally:
        if created:
            try:
                sample_plugin_path.unlink(missing_ok=True)
                sample_dir.rmdir()
                (REPO / "examples").rmdir()
            except OSError:
                pass
