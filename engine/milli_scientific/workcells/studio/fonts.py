"""Use the original studio fonts when installed and a redistributable fallback elsewhere."""
from pathlib import Path

SYSTEM_FONTS = Path("/usr/share/fonts/truetype")
BUNDLED = Path(__file__).resolve().parents[3] / "fonts" / "DejaVuSansMono.ttf"
STYLES = {
    "regular": ("dejavu/DejaVuSans.ttf",),
    "bold": ("dejavu/DejaVuSans-Bold.ttf",),
    "italic": ("liberation/LiberationSerif-Italic.ttf", "liberation2/LiberationSerif-Italic.ttf"),
}


def font_path(style):
    for rel in STYLES[style]:
        path = SYSTEM_FONTS / rel
        if path.is_file():
            return path
    return BUNDLED


def load_font(style):
    import bpy
    return bpy.data.fonts.load(str(font_path(style)), check_existing=True)
