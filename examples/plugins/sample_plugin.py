"""Sample LibreCam Python plugin (chunk S08 08J).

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
