"""Sample node plugin for LibreCam's processing graph.

Registers two nodes:

* ``sample.gamma``  one image in, one out; a gamma curve on the colour channels.
* ``sample.blend``  two images in, one out; blends them with a chosen operation.

A node is a function decorated with ``node``. Images are NumPy arrays of shape (height, width, 4),
dtype float32, premultiplied RGBA with the origin at the top left. The function receives the
checked parameters as a dict, then one array per input, and returns one array per output (a single
array for a single output, otherwise a tuple). Raising is fine: the error is shown to the user and
the rest of the graph keeps working.
"""

import numpy as np

from librecam_nodes import Param, node


@node(
    "sample.gamma",
    inputs=["in"],
    outputs=["out"],
    params=[
        Param("gamma", "float", default=1.0, min=0.1, max=5.0, doc="Gamma; above 1 brightens."),
    ],
)
def gamma(params, image):
    out = image.copy()
    colour = np.clip(image[..., :3], 0.0, None)
    out[..., :3] = np.power(colour, 1.0 / params["gamma"])
    return out


@node(
    "sample.blend",
    inputs=["a", "b"],
    outputs=["out"],
    params=[
        Param("mode", "choice", default="mix", choices=["mix", "add", "multiply"], doc="How to combine."),
        Param("amount", "float", default=0.5, min=0.0, max=1.0, doc="Weight of b in a mix."),
    ],
)
def blend(params, a, b):
    if a.shape != b.shape:
        raise ValueError(f"inputs differ in size: {a.shape[:2]} and {b.shape[:2]}")
    mode = params["mode"]
    if mode == "add":
        return a + b
    if mode == "multiply":
        return a * b
    weight = np.float32(params["amount"])
    return a * (1.0 - weight) + b * weight
