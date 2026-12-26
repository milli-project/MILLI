"""Apply sampled visuals to an editable MuJoCo spec and its portable MJCF export."""
from functools import lru_cache
from io import BytesIO
from itertools import product
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from .interface import Renderer

_ROOT = Path(__file__).resolve().parents[2]
# MuJoCo 3.16's built-in OpenGL backend supplies ambient light only for
# mjLIGHT_POINT. A spot with cutoff=180 and exponent=0 is omnidirectional.
# A single shadow map cannot cover that full sphere.
_LIGHTS = {
    "sun": ("directional", 0., 0., True),
    "point": ("spot", 180., 0., False),
    "spot": ("spot", 45., 10., True),
    "area": ("spot", 85., 1., True),
}
_SURFACE = "_milli_surface"
_TEXTURE = "_milli_texture"


def _file(filename):
    path = (_ROOT / filename).resolve()
    if not path.is_relative_to(_ROOT) or not path.is_file():
        raise ValueError(f"Missing or external rendering asset {filename!r}")
    return path


def _xml_values(attrs):
    return {key: " ".join(map(str, val)) if isinstance(val, (tuple, list, np.ndarray))
            else str(val).lower() if isinstance(val, bool) else str(val)
            for key, val in attrs.items()}


def _lights(settings):
    # OpenGL exposes RGB light coefficients, not a camera film exposure.
    # Split the requested ambient level between the active lamps.
    lamps = settings["lights"]
    gain = 2.0 ** settings["exposure"]
    ambient = gain * settings["ambient"] / max(1, len(lamps))
    for source in lamps:
        direction = np.subtract(source["target"], source["position"])
        length = np.linalg.norm(direction)
        if length == 0:
            raise ValueError("light position and target must differ")
        energy = gain * source["intensity"]
        color = np.asarray(source["color"]) * energy / max(1, len(lamps))
        kind, cutoff, exponent, shadows = _LIGHTS[source["type"]]
        yield dict(name=source["name"], type=kind, pos=source["position"],
                   cutoff=cutoff, exponent=exponent, castshadow=shadows,
                   dir=direction / length, intensity=energy, bulbradius=source["size"] / 2,
                   ambient=[ambient]*3, diffuse=color, specular=color * .6)


def _lighting_issues(lighting):
    kinds = {light["type"] for light in lighting["lights"]}
    issues = []
    if "area" in kinds:
        issues.append("lighting.area approximated by wide-angle spotlights")
    if "point" in kinds:
        issues.append("lighting.point uses omnidirectional spotlights without shadows")
    if lighting["exposure"]:
        issues.append("lighting.exposure approximated by light gain")
    return issues


def _png(image):
    stream = BytesIO()
    image.save(stream, format="PNG", compress_level=1)
    return stream.getvalue()


def _sky_png(path):
    """Convert an equirectangular panorama into six square skybox faces."""
    from PIL import Image
    if path.suffix.lower() in (".hdr", ".exr"):
        import cv2
        linear = cv2.imdecode(np.fromfile(path, np.uint8), cv2.IMREAD_UNCHANGED)
        if linear is None:
            raise ValueError(f"Cannot decode {path}")
        linear = np.maximum(0., linear[:, :, ::-1])
        pixels = np.uint8(255 * (linear / (1 + linear)) ** (1 / 2.2))
    else:
        with Image.open(path) as image:
            pixels = np.asarray(image.convert("RGB"))
    height, width = pixels.shape[:2]
    side = min(512, max(1, width // 4))
    v, u = np.mgrid[:side, :side] * (2 / side) + (1 / side - 1)
    one = np.ones_like(u)
    faces = []
    for x, y, z in ((one, -v, -u), (-one, -v, u), (u, one, v),
                    (u, -one, -v), (u, -v, one), (-u, -v, -one)):
        col = (np.arctan2(z, x) / (2*np.pi) + .5) * width
        row = (.5 - np.arctan2(y, np.hypot(x, z)) / np.pi) * height
        faces.append(pixels[row.astype(int).clip(0, height - 1), col.astype(int) % width])
    return _png(Image.fromarray(np.vstack(faces)))


# Each face has its own four vertices to keep box normals flat. A static
# skin bound to world is visible even in cameras that hide all sites. It
# adds no bodies, collision geoms or sites and leaves scene statistics alone.
_CORNERS = np.array(list(product([-.5, .5], repeat=3)))
_QUADS = [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1],
          [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]]
_FACES = [i + j for i in range(0, 24, 4) for j in (0, 1, 2, 0, 2, 3)]
_BONE = dict(bindpos=[0, 0, 0], bindquat=[1, 0, 0, 0],
             vertid=list(range(24)), vertweight=[1.] * 24)


def _rotation(degrees):
    """XYZ rotations in the same frame as the Blender room descriptions."""
    quat, matrix = np.empty(4), np.empty(9)
    mj.mju_euler2Quat(quat, np.deg2rad(degrees), "XYZ")
    mj.mju_quat2Mat(matrix, quat)
    return matrix.reshape(3, 3)


def _room_issues(props):
    shapes = sorted({prop.get("shape", "box") for prop in props} - {"box"})
    if shapes:
        return [f"background shapes {', '.join(shapes)} approximated by oriented boxes"]
    return []


def _prop_color(background, prop):
    # Room v1 stores the author's swatches as linear RGB. Fixed-function
    # OpenGL expects display values. Legacy decor already used those values.
    if background.get("room_version") == 1:
        return [v**(1/2.2) for v in prop["color"]]
    return prop["color"]


def _background(settings, write_sky):
    color = settings["color"]
    sky = dict(name="_milli_sky", type="skybox")
    if settings["type"] in ("image", "hdri"):
        data = _sky_png(_file(settings["file"]))
        sky.update(file=write_sky(data), gridsize=[6, 1], gridlayout="RLUDFB")
    else:
        sky.update(builtin="flat", width=16, height=16, rgb1=color, rgb2=color)
    props = []
    for i, prop in enumerate(settings.get("props", [])):
        vertices = _CORNERS[_QUADS] * prop["size"]
        if "rotation" in prop:
            vertices = vertices @ _rotation(prop["rotation"]).T
        props.append(dict(name=f"_milli_decor_{i}", group=2, rgba=[*_prop_color(settings, prop), 1.],
                          vertex=(vertices + prop["position"]).ravel(), face=_FACES))
    return sky, props


def _matches(target, name, asset):
    return (target in ("*", name) or
            (target == "table" and (asset in ("workbench", "product_table") or
                                    asset.endswith(("_desk", "_table", "_bench")))))


def _surface(material):
    roughness = material["roughness"]
    metallic = material["metallic"]
    # Use shininess/specular as well for the built-in OpenGL viewer.
    attrs = dict(roughness=roughness, metallic=metallic, shininess=1. - roughness,
                 specular=.25 + .75 * metallic, rgba=[*material["color"], 1.])
    if material.get("preset"):
        # File textures already cover one tile. Procedural tiles contain
        # several features so the characteristic scale is preserved in metres.
        counts = {"terrazzo": 20, "white_quartz": 32, "brushed_steel": 128,
                  "graphite_metal": 128, "slate": 4}
        repeat = 1. / (material["tile_size"] * counts.get(material["preset"], 1))
        # The target colour is already in the texture. Avoid double tinting.
        attrs.update(texuniform=True, texrepeat=[repeat, repeat], rgba=[1.] * 4)
    return attrs


def _pattern(preset):
    """Periodic material detail. Fixed coordinates keep it stable across frames and exports."""
    y, x = np.indices((512, 512), dtype=np.float32) / 512

    def grain(u, v):
        return np.mod(np.sin(u * 12.9898 + v * 78.233) * 43758.5453, 1.) - .5

    fine = grain(x * 512, y * 512)
    if preset in ("terrazzo", "white_quartz"):
        scale = 20 if preset == "terrazzo" else 32
        u, v = x * scale, y * scale
        i, j = np.floor(u), np.floor(v)
        a, b = grain(i, j), grain(i + 35, j - 49)
        dx, dy = u - i - .5 + .29*a, v - j - .5 + .29*b
        chips = (dx + b*dy)**2 + 1.7*dy**2 < (.25 + .23*a)**2
        contrast = 1.45 if preset == "terrazzo" else .48
        return 1 + .11*fine + chips * contrast * grain(i + 3, j + 18)
    if preset == "brushed_steel":
        lines = grain(np.floor(128*y), 1)
        return 1 + .16*fine + .72*lines + .12*np.cos(8*np.pi*y)
    if preset == "graphite_metal":
        return 1 + .48*fine + .32*grain(np.floor(x*128), np.floor(y*128))
    if preset == "slate":
        u, v = 2*np.pi*x, 2*np.pi*y
        strata = 5*v + 2*np.sin(u + .6*np.cos(3*v)) + .4*np.sin(7*u + v)
        return 1 + .13*fine + .17*np.sin(strata) + .095*np.cos(2*strata + 5*u)
    raise ValueError(f"Unknown procedural material {preset!r}")


@lru_cache(maxsize=8)
def _preset_png(preset, color, texture, texture_mean):
    """Bake the tint in linear RGB, then encode it for the OpenGL colour texture."""
    from PIL import Image
    if texture:
        with Image.open(_file(texture)) as image:
            image.thumbnail((1024, 1024))
            rgb = np.asarray(image.convert("RGB"), dtype=np.float32) / 255
        linear = np.where(rgb <= .04045, rgb/12.92, ((rgb+.055)/1.055)**2.4)
        detail = linear / np.maximum(np.asarray(texture_mean, np.float32), 1.e-6)
    else:
        detail = _pattern(preset)[..., None]
    tinted = np.clip(detail * np.asarray(color, np.float32), 0., 1.)
    srgb = np.where(tinted <= .0031308, 12.92*tinted, 1.055*tinted**(1/2.4) - .055)
    return _png(Image.fromarray(np.uint8(np.rint(255*srgb))))


def _material_issues(materials):
    if any(item.get("normal_map") or item.get("roughness_map") for item in materials):
        return ["materials use OpenGL highlights and scalar roughness without normal or roughness maps"]
    return []


def _texture(material, name, store):
    path = material.get("texture")
    if material.get("preset"):
        data = _preset_png(material["preset"], tuple(material["color"]), path,
                           tuple(material.get("texture_mean", ())))
        return store(f"{_TEXTURE}_{name}.png", data)
    if not path:
        return None
    source = _file(path)
    if source.suffix.lower() == ".png":
        return source.as_posix()
    if source.suffix.lower() in (".jpg", ".jpeg"):
        from PIL import Image
        with Image.open(source) as image:
            return store(f"{_TEXTURE}_{name}.png", _png(image.convert("RGB")))
    raise ValueError(f"Unsupported material texture {path!r}")


class MujocoRenderer(Renderer):
    """Bind to an assembled but uncompiled MjSpec. Never touch MJCF contact masks."""

    def __init__(self, spec, assets=None):
        self.spec = spec
        self.assets = assets or {}

    def set_lighting(self, lighting):
        for light in self.spec.lights:
            light.active = False
        self.spec.visual.headlight.active = False
        for attrs in _lights(lighting):
            attrs["type"] = getattr(mj.mjtLightType, "mjLIGHT_" + attrs["type"].upper())
            self.spec.worldbody.add_light(**attrs)
        return _lighting_issues(lighting)

    def _store(self, filename, data):
        self.spec.assets[filename] = data
        return filename

    def set_background(self, background):
        sky, props = _background(background, lambda data: self._store("_milli_sky.png", data))
        sky["type"] = mj.mjtTexture.mjTEXTURE_SKYBOX
        if "builtin" in sky:
            sky["builtin"] = mj.mjtBuiltin.mjBUILTIN_FLAT
        if "gridlayout" in sky:
            sky["gridlayout"] = sky["gridlayout"].ljust(12, ".")
        self.spec.add_texture(**sky)
        for attrs in props:
            vertex = attrs.pop("vertex")
            self.spec.add_skin(**attrs, vert=vertex, bodyname=["world"],
                               bindpos=_BONE["bindpos"], bindquat=_BONE["bindquat"],
                               vertid=[_BONE["vertid"]], vertweight=[_BONE["vertweight"]])
        if background["type"] == "hdri":
            return ["background.hdri uses a tone-mapped skybox without environment lighting"]
        return _room_issues(background.get("props", ()))

    def set_materials(self, materials):
        groups = {}
        for geom in self.spec.geoms:
            if geom.group == 3:
                continue
            parent = geom.parent.name
            name = (parent if "/" in parent else geom.name).partition("/")[0]
            groups.setdefault(name, []).append(geom)
        missing = {item["target"] for item in materials}
        for name, geoms in groups.items():
            matches = [item for item in materials
                       if _matches(item["target"], name, self.assets.get(name, name))]
            if not matches:
                continue
            missing.difference_update(item["target"] for item in matches)
            item = matches[-1]
            surface = _surface(item)
            mat = self.spec.add_material(name=name + "/" + _SURFACE, **surface)
            filename = _texture(item, name, self._store)
            if filename:
                tex = self.spec.add_texture(name=name + "/" + _TEXTURE,
                                            type=mj.mjtTexture.mjTEXTURE_2D, file=filename)
                mat.textures[mj.mjtTextureRole.mjTEXROLE_RGB] = tex.name
            for geom in geoms:
                geom.material = mat.name
                geom.rgba[:3] = surface["rgba"][:3]
        return _material_issues(materials) + [
            f"materials.{name} did not match a visible instance" for name in sorted(missing)]


def apply_xml(root, visual, files):
    """Write matching settings to the export root, storing the portable skybox beside it."""
    if "lighting" in visual:
        ET.SubElement(ET.SubElement(root, "visual"), "headlight", active="0")
        for attrs in _lights(visual["lighting"]):
            ET.SubElement(root.find("worldbody"), "light", **_xml_values(attrs))
    if "background" in visual:
        def store(data):
            files.mkdir(exist_ok=True)
            path = files / "_milli_sky.png"
            path.write_bytes(data)
            return f"{files.name}/{path.name}"

        sky, props = _background(visual["background"], store)
        ET.SubElement(root.find("asset"), "texture", **_xml_values(sky))
        if props:
            deformable = ET.SubElement(root, "deformable")
            for attrs in props:
                skin = ET.SubElement(deformable, "skin", **_xml_values(attrs))
                ET.SubElement(skin, "bone", body="world", **_xml_values(_BONE))


def apply_child_xml(child, name, asset, materials, *, folder, replace_lights=False):
    """Use local names so MJCF attach prefixes match the in-memory spec."""
    if replace_lights:
        for light in child.iter("light"):
            light.set("active", "false")
    matches = [item for item in materials if _matches(item["target"], name, asset)]
    if not matches:
        return
    item = matches[-1]
    resources = child.find("asset")
    if resources is None:
        resources = ET.SubElement(child, "asset")
    attrs = _surface(item)

    def store(filename, data):
        # Stage generated PNGs for the same portable asset copier as native files.
        path = folder / filename
        path.write_bytes(data)
        return path.as_posix()

    filename = _texture(item, name, store)
    if filename:
        ET.SubElement(resources, "texture", name=_TEXTURE, type="2d", file=filename)
        attrs["texture"] = _TEXTURE
    ET.SubElement(resources, "material", name=_SURFACE, **_xml_values(attrs))
    for geom in child.findall("worldbody//geom"):
        if geom.get("group") != "3":
            alpha = geom.get("rgba", "0 0 0 1").split()[-1]
            geom.set("rgba", " ".join(map(str, (*attrs["rgba"][:3], alpha))))
            geom.set("material", _SURFACE)
