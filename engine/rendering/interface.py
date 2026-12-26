"""Render an already sampled visual configuration without drawing new random values."""
from typing import Protocol, runtime_checkable


@runtime_checkable
class Renderer(Protocol):
    """Apply settings to a freshly assembled scene, once before the first frame.

    Positions, targets and full dimensions are in metres. Colors are RGB triples
    and exposure is in stops. Return a list of unsupported features or
    approximations so a caller can choose whether to accept that rendering.
    """

    def set_lighting(self, lighting: dict) -> list[str]: ...

    def set_background(self, background: dict) -> list[str]: ...

    def set_materials(self, materials: list[dict]) -> list[str]: ...

    def apply_randomization(self, visual: dict) -> list[str]:
        diagnostics = []
        for key, apply in (("lighting", self.set_lighting),
                           ("background", self.set_background),
                           ("materials", self.set_materials)):
            if key in visual:
                diagnostics.extend(apply(visual[key]))
        return diagnostics
