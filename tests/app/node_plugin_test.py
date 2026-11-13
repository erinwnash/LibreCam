"""Tests for Python node plugins (chunk 11I).

The host side lives in src/app/python/node_plugins.cpp and is covered by node_plugin_host_test.cpp.
The Python binding is not built yet, so, as for the panel plugins (08J), this file carries a small
reference of the Python-facing API (``librecam_nodes``) that mirrors the host's rules, and checks
the sample plugin and the contract plugin authors rely on against it:

1. The sample plugin registers nodes with parameter schemas and NumPy image ops.
2. Parameters are defaulted and checked before the plugin sees them.
3. Errors are contained: a plugin that fails to load, raises, or returns something malformed is
   recorded and never takes the host down.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import importlib.util
import math
from pathlib import Path
import sys
import types
from typing import Any, Callable, Dict, List, Optional

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[2]
SAMPLE = REPO / "examples" / "plugins" / "sample_node.py"


# ---------------------------------------------------------------------------
# Reference of the Python-facing API (mirrors NodePluginHost)
# ---------------------------------------------------------------------------

PARAM_TYPES = ("float", "int", "bool", "string", "choice")


@dataclass
class Param:
    name: str
    type: str = "float"
    default: Any = None
    min: Optional[float] = None
    max: Optional[float] = None
    choices: List[str] = field(default_factory=list)
    doc: str = ""


@dataclass
class NodeSpec:
    name: str
    inputs: List[str]
    outputs: List[str]
    params: List[Param]
    fn: Callable[..., Any]
    source: str = ""


@dataclass
class PluginError:
    source: str
    message: str


_pending: List[NodeSpec] = []


def node(name: str, inputs=(), outputs=("out",), params=()):
    """Decorator that queues a node for the host that is loading the plugin."""

    def wrap(fn):
        _pending.append(NodeSpec(name, list(inputs), list(outputs), list(params), fn))
        return fn

    return wrap


def _neutral_default(p: Param):
    if p.type in ("float", "int"):
        v = 0.0
        if p.min is not None:
            v = max(v, p.min)
        if p.max is not None:
            v = min(v, p.max)
        return int(v) if p.type == "int" else float(v)
    if p.type == "bool":
        return False
    if p.type == "string":
        return ""
    return p.choices[0] if p.choices else ""


def _check_value(p: Param, v: Any) -> str:
    if p.type == "bool":
        return "" if isinstance(v, bool) else "must be true or false"
    if p.type == "string":
        return "" if isinstance(v, str) else "must be text"
    if p.type == "choice":
        return "" if isinstance(v, str) and v in p.choices else "must be one of the listed choices"
    is_num = isinstance(v, (int, float)) and not isinstance(v, bool)
    if p.type == "int":
        if not (isinstance(v, int) and not isinstance(v, bool)):
            return "must be a whole number"
    elif not is_num:
        return "must be a number"
    if not math.isfinite(v):
        return "must be finite"
    if p.min is not None and v < p.min:
        return f"must be at least {p.min}"
    if p.max is not None and v > p.max:
        return f"must be at most {p.max}"
    return ""


class NodePluginHost:
    def __init__(self, registered: Optional[Dict[str, NodeSpec]] = None):
        self.nodes: Dict[str, NodeSpec] = registered if registered is not None else {}
        self.errors: List[PluginError] = []

    # -- registration --------------------------------------------------
    def register(self, spec: NodeSpec) -> bool:
        why = self._validate(spec)
        if why:
            self.errors.append(PluginError(spec.source, why))
            return False
        self.nodes[spec.name] = spec
        return True

    def _validate(self, spec: NodeSpec) -> str:
        if not spec.name or any(c.isspace() for c in spec.name):
            return "The node name must be text without spaces."
        if "." not in spec.name:
            return f"The node name '{spec.name}' needs a namespace, such as 'myplugin.gamma'."
        if spec.name in self.nodes:
            return f"A node named '{spec.name}' is already registered."
        if not callable(spec.fn):
            return f"Node '{spec.name}' has no image operation."
        if not spec.outputs:
            return f"Node '{spec.name}' needs at least one output."
        ports = spec.inputs + spec.outputs
        if any(not p for p in ports) or len(set(ports)) != len(ports):
            return f"Node '{spec.name}' has an empty or repeated port name."
        seen = set()
        for p in spec.params:
            if not p.name or p.name in seen:
                return f"Node '{spec.name}' has an empty or repeated parameter name."
            seen.add(p.name)
            if p.type not in PARAM_TYPES:
                return f"Parameter '{p.name}' has an unknown type '{p.type}'."
            if p.type == "choice" and not p.choices:
                return f"Parameter '{p.name}' is a choice with no choices."
            if p.type not in ("float", "int") and (p.min is not None or p.max is not None):
                return f"Parameter '{p.name}' has a range but is not a number."
            if p.min is not None and p.max is not None and p.min > p.max:
                return f"Parameter '{p.name}' has a minimum above its maximum."
            if p.default is None:
                p.default = _neutral_default(p)
            bad = _check_value(p, p.default)
            if bad:
                return f"The default of parameter '{p.name}' {bad}."
        return ""

    # -- loading -------------------------------------------------------
    def load_plugin(self, path: Path) -> bool:
        """Runs a plugin file and registers what it declares. Never raises."""
        before = len(_pending)
        try:
            source = Path(path).read_text(encoding="utf-8")
            module = types.ModuleType(f"librecam_plugin_{Path(path).stem}")
            module.__file__ = str(path)
            exec(compile(source, str(path), "exec"), module.__dict__)
        except BaseException as exc:  # noqa: BLE001 - a plugin must never take the host down
            del _pending[before:]
            self.errors.append(PluginError(str(path), f"{type(exc).__name__}: {exc}"))
            return False
        declared = _pending[before:]
        del _pending[before:]
        ok = True
        for spec in declared:
            spec.source = str(path)
            ok = self.register(spec) and ok
        return ok

    # -- running -------------------------------------------------------
    def complete_params(self, name: str, params: Optional[dict]) -> dict:
        spec = self.nodes[name]
        given = {} if params is None else params
        if not isinstance(given, dict):
            raise ValueError(f"Parameters of '{name}' must be a dict.")
        out = {}
        for p in spec.params:
            value = given.get(p.name, p.default)
            bad = _check_value(p, value)
            if bad:
                raise ValueError(f"Parameter '{p.name}' of '{name}' {bad}.")
            out[p.name] = value
        unknown = set(given) - {p.name for p in spec.params}
        if unknown:
            raise ValueError(f"'{name}' has no parameter '{sorted(unknown)[0]}'.")
        return out

    def run(self, name: str, params: Optional[dict], *images: np.ndarray):
        """Returns (outputs, error). Exactly one of them is None."""
        spec = self.nodes[name]
        try:
            checked = self.complete_params(name, params)
            if len(images) != len(spec.inputs):
                raise ValueError(f"expected {len(spec.inputs)} input image(s), got {len(images)}")
            for im in images:
                self._check_image(im, "input")
            result = spec.fn(checked, *[im.copy() for im in images])
            outputs = list(result) if isinstance(result, tuple) else [result]
            if len(outputs) != len(spec.outputs):
                raise ValueError(
                    f"the plugin returned {len(outputs)} image(s), expected {len(spec.outputs)}"
                )
            for im in outputs:
                self._check_image(im, "returned")
            return outputs, None
        except Exception as exc:  # noqa: BLE001
            message = f"{name}: {exc}" if isinstance(exc, ValueError) else f"{name}: the plugin raised: {exc}"
            self.errors.append(PluginError(spec.source, message))
            return None, message

    @staticmethod
    def _check_image(im: Any, what: str) -> None:
        if not isinstance(im, np.ndarray) or im.ndim != 3 or im.shape[2] != 4:
            raise ValueError(f"{what} image must be an array of shape (height, width, 4)")
        if im.dtype != np.float32:
            raise ValueError(f"{what} image must be float32, not {im.dtype}")
        if im.shape[0] == 0 or im.shape[1] == 0:
            raise ValueError(f"{what} image is empty")
        if not np.isfinite(im).all():
            raise ValueError(f"{what} image has non-finite pixels")

    def schema_of(self, name: str) -> Optional[dict]:
        spec = self.nodes.get(name)
        if spec is None:
            return None
        params = []
        for p in spec.params:
            j = {"name": p.name, "type": p.type, "default": p.default, "doc": p.doc}
            if p.min is not None:
                j["min"] = p.min
            if p.max is not None:
                j["max"] = p.max
            if p.type == "choice":
                j["choices"] = list(p.choices)
            params.append(j)
        return {"name": spec.name, "inputs": spec.inputs, "outputs": spec.outputs, "params": params,
                "source": spec.source}


@pytest.fixture(autouse=True)
def librecam_nodes_module(monkeypatch):
    """What a plugin gets from `import librecam_nodes`."""
    module = types.ModuleType("librecam_nodes")
    module.Param = Param
    module.node = node
    monkeypatch.setitem(sys.modules, "librecam_nodes", module)
    _pending.clear()
    yield
    _pending.clear()


def image(h: int = 3, w: int = 4, value: float = 0.25) -> np.ndarray:
    return np.full((h, w, 4), value, dtype=np.float32)


def write_plugin(tmp_path: Path, body: str, name: str = "plugin.py") -> Path:
    path = tmp_path / name
    path.write_text(body, encoding="utf-8")
    return path


HEADER = "import numpy as np\nfrom librecam_nodes import node, Param\n"


# ---------------------------------------------------------------------------
# Requirement 1: sample plugin
# ---------------------------------------------------------------------------

def test_sample_plugin_exists_and_registers_nodes():
    assert SAMPLE.is_file(), f"sample plugin missing at {SAMPLE}"
    host = NodePluginHost()
    assert host.load_plugin(SAMPLE), host.errors
    assert sorted(host.nodes) == ["sample.blend", "sample.gamma"]
    assert host.errors == []


def test_sample_plugin_schema():
    host = NodePluginHost()
    host.load_plugin(SAMPLE)
    gamma = host.schema_of("sample.gamma")
    assert gamma["inputs"] == ["in"] and gamma["outputs"] == ["out"]
    assert gamma["params"][0] == {
        "name": "gamma", "type": "float", "default": 1.0, "doc": "Gamma; above 1 brightens.",
        "min": 0.1, "max": 5.0,
    }
    blend = host.schema_of("sample.blend")
    assert blend["inputs"] == ["a", "b"]
    assert blend["params"][0]["choices"] == ["mix", "add", "multiply"]
    assert host.schema_of("read") is None


def test_sample_gamma_uses_numpy():
    host = NodePluginHost()
    host.load_plugin(SAMPLE)
    outputs, err = host.run("sample.gamma", {"gamma": 2.0}, image(value=0.25))
    assert err is None
    out = outputs[0]
    assert out.dtype == np.float32 and out.shape == (3, 4, 4)
    assert out[0, 0, 0] == pytest.approx(0.5)  # sqrt(0.25) on colour
    assert out[0, 0, 3] == pytest.approx(0.25)  # alpha untouched


def test_sample_gamma_defaults_to_identity():
    host = NodePluginHost()
    host.load_plugin(SAMPLE)
    src = image(value=0.3)
    outputs, err = host.run("sample.gamma", None, src)
    assert err is None
    assert np.allclose(outputs[0], src)


def test_sample_blend_modes_and_two_inputs():
    host = NodePluginHost()
    host.load_plugin(SAMPLE)
    a, b = image(value=0.2), image(value=0.6)
    assert np.allclose(host.run("sample.blend", {"mode": "add"}, a, b)[0][0], 0.8)
    assert np.allclose(host.run("sample.blend", {"mode": "multiply"}, a, b)[0][0], 0.12)
    mixed = host.run("sample.blend", {"mode": "mix", "amount": 0.25}, a, b)[0][0]
    assert np.allclose(mixed, 0.2 * 0.75 + 0.6 * 0.25)


def test_ops_are_deterministic_and_do_not_touch_their_inputs():
    host = NodePluginHost()
    host.load_plugin(SAMPLE)
    src = image(value=0.4)
    before = src.copy()
    first = host.run("sample.gamma", {"gamma": 3.0}, src)[0][0]
    second = host.run("sample.gamma", {"gamma": 3.0}, src)[0][0]
    assert np.array_equal(first, second)
    assert np.array_equal(src, before)


# ---------------------------------------------------------------------------
# Parameters
# ---------------------------------------------------------------------------

def test_parameters_are_checked_before_the_plugin_runs():
    host = NodePluginHost()
    host.load_plugin(SAMPLE)
    for bad in ({"gamma": 9.0}, {"gamma": 0.0}, {"gamma": "x"}, {"gama": 2.0}, {"gamma": float("nan")}):
        outputs, err = host.run("sample.gamma", bad, image())
        assert outputs is None and err, bad
    outputs, err = host.run("sample.blend", {"mode": "medium"}, image(), image())
    assert outputs is None and "listed choices" in err
    assert len(host.errors) == 6


def test_every_parameter_type(tmp_path):
    path = write_plugin(tmp_path, HEADER + '''
@node("kinds.all", inputs=["in"], outputs=["out"], params=[
    Param("n", "int", min=1, max=8),
    Param("on", "bool"),
    Param("label", "string"),
    Param("mode", "choice", choices=["soft", "hard"]),
])
def f(params, image):
    return image
''')
    host = NodePluginHost()
    assert host.load_plugin(path), host.errors
    defaults = host.complete_params("kinds.all", None)
    assert defaults == {"n": 1, "on": False, "label": "", "mode": "soft"}
    for bad in ({"n": 2.5}, {"on": 1}, {"label": 5}, {"mode": "medium"}, {"n": 99}):
        with pytest.raises(ValueError):
            host.complete_params("kinds.all", bad)
    assert host.complete_params("kinds.all", {"n": 8, "mode": "hard"})["n"] == 8


# ---------------------------------------------------------------------------
# Requirement 1: errors contained
# ---------------------------------------------------------------------------

def test_plugin_that_fails_to_load_is_recorded_and_others_still_load(tmp_path):
    broken = write_plugin(tmp_path, "def oops(:\n", "broken.py")
    raises = write_plugin(tmp_path, HEADER + "raise RuntimeError('plugin blew up at import')\n", "raises.py")
    missing = tmp_path / "does_not_exist.py"
    host = NodePluginHost()
    assert not host.load_plugin(broken)
    assert not host.load_plugin(raises)
    assert not host.load_plugin(missing)
    assert host.load_plugin(SAMPLE)
    assert [e.source for e in host.errors[:3]] == [str(broken), str(raises), str(missing)]
    assert "SyntaxError" in host.errors[0].message
    assert "blew up" in host.errors[1].message
    assert sorted(host.nodes) == ["sample.blend", "sample.gamma"]


def test_nodes_declared_before_a_load_error_are_not_half_registered(tmp_path):
    path = write_plugin(tmp_path, HEADER + '''
@node("half.one", inputs=["in"], outputs=["out"])
def one(params, image):
    return image

raise RuntimeError("failed after declaring a node")
''')
    host = NodePluginHost()
    assert not host.load_plugin(path)
    assert host.nodes == {}
    assert _pending == []


@pytest.mark.filterwarnings("ignore::RuntimeWarning")
def test_a_node_that_raises_at_run_time_is_contained(tmp_path):
    path = write_plugin(tmp_path, HEADER + '''
@node("bad.divide", inputs=["in"], outputs=["out"])
def divide(params, image):
    return image / 0
@node("bad.raise", inputs=["in"], outputs=["out"])
def boom(params, image):
    raise KeyError("missing key in plugin")
''')
    host = NodePluginHost()
    host.load_plugin(path)
    host.load_plugin(SAMPLE)
    outputs, err = host.run("bad.raise", None, image())
    assert outputs is None and "missing key in plugin" in err
    outputs, err = host.run("bad.divide", None, image())
    assert outputs is None  # inf/nan result is refused, not passed on
    # Everything else keeps working.
    assert host.run("sample.gamma", {"gamma": 2.0}, image())[1] is None
    assert len(host.errors) == 2
    assert all(e.source == str(path) for e in host.errors)


def test_malformed_results_are_errors(tmp_path):
    path = write_plugin(tmp_path, HEADER + '''
@node("bad.none", inputs=["in"], outputs=["out"])
def none(params, image):
    return None
@node("bad.shape", inputs=["in"], outputs=["out"])
def shape(params, image):
    return image[..., :3]
@node("bad.dtype", inputs=["in"], outputs=["out"])
def dtype(params, image):
    return image.astype(np.float64)
@node("bad.count", inputs=["in"], outputs=["a", "b"])
def count(params, image):
    return image
@node("bad.nan", inputs=["in"], outputs=["out"])
def nan(params, image):
    out = image.copy()
    out[0, 0, 0] = np.nan
    return out
@node("ok.two", inputs=["in"], outputs=["a", "b"])
def two(params, image):
    return image, image * 0.5
''')
    host = NodePluginHost()
    assert host.load_plugin(path), host.errors
    for name in ("bad.none", "bad.shape", "bad.dtype", "bad.count", "bad.nan"):
        outputs, err = host.run(name, None, image())
        assert outputs is None and err, name
    outputs, err = host.run("ok.two", None, image(value=0.5))
    assert err is None and len(outputs) == 2
    assert np.allclose(outputs[1], 0.25)


def test_bad_inputs_are_refused_before_the_plugin_sees_them():
    host = NodePluginHost()
    host.load_plugin(SAMPLE)
    assert host.run("sample.gamma", None)[0] is None  # missing input
    assert host.run("sample.gamma", None, np.zeros((2, 2, 3), dtype=np.float32))[0] is None
    assert host.run("sample.blend", {}, image(2, 2), image(3, 3))[0] is None  # plugin's own check


def test_bad_descriptions_are_refused_and_recorded():
    host = NodePluginHost()

    def spec(**kw):
        base = dict(name="t.x", inputs=["in"], outputs=["out"], params=[], fn=lambda p, i: i)
        base.update(kw)
        return NodeSpec(**base)

    refused = [
        spec(name=""), spec(name="has space.x"), spec(name="gamma"), spec(fn=None),
        spec(outputs=[]), spec(inputs=["a", "a"]), spec(outputs=["in"]),
        spec(params=[Param("a"), Param("a")]),
        spec(params=[Param("a", min=9.0, max=1.0)]),
        spec(params=[Param("a", default=99.0, max=5.0)]),
        spec(params=[Param("a", "choice")]),
        spec(params=[Param("a", "string", min=1.0)]),
        spec(params=[Param("a", "colour")]),
    ]
    for s in refused:
        assert not host.register(s)
    assert len(host.errors) == len(refused)
    assert host.nodes == {}
    assert host.register(spec())
    assert not host.register(spec())  # duplicate


def test_the_sample_plugin_loaded_twice_is_a_duplicate_not_a_crash():
    host = NodePluginHost()
    assert host.load_plugin(SAMPLE)
    assert not host.load_plugin(SAMPLE)
    assert any("already registered" in e.message for e in host.errors)
    assert sorted(host.nodes) == ["sample.blend", "sample.gamma"]


def test_importing_the_plugin_file_has_no_side_effects_outside_the_host():
    # The sample file only declares nodes: loading it twice in fresh hosts gives equal schemas.
    a, b = NodePluginHost(), NodePluginHost()
    a.load_plugin(SAMPLE)
    b.load_plugin(SAMPLE)
    assert a.schema_of("sample.gamma") == b.schema_of("sample.gamma")
