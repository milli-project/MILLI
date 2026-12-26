"""Apply a resolved visual plan to one transient MuJoCo camera view."""
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from .interface import Renderer
from .mujoco import (_lighting_issues, _lights, _matches, _material_issues,
                     _prop_color, _room_issues, _rotation, _surface, _texture)


def load_visual(filename):
    path = Path(filename)
    if not path.is_absolute():
        raise ValueError("MILLI_RANDOMIZATION_FILE must be an absolute path")
    return json.loads(path.read_text(encoding="utf-8"))


class PreviewRenderer(Renderer):
    """Bind after update_scene. Neither the compiled model nor MjData is edited."""

    def __init__(self, model, scene, *, context=None):
        self.model = model
        self.scene = scene
        self._context = context
        self._textures = {}

    @classmethod
    def from_viewer(cls, viewer):
        # MuJoCo 3.16 exposes the scene publicly but keeps its GPU context
        # private. A bare MjvScene still supports colours without texture uploads.
        return cls(viewer.model, viewer.scene, context=getattr(viewer, "_mjr_context", None))

    def _upload(self, item, surface):
        """Use context-local texture and material slots after the native model's slots."""
        context = self._context
        if context is None:
            return None
        key = json.dumps(item, sort_keys=True)
        if key in self._textures:
            return self._textures[key]
        if context.ntexture >= len(context.texture):
            return None
        matid = self.model.nmat + len(self._textures)
        if matid >= len(context.mat_texuniform):
            return None
        from OpenGL.GL import glGenTextures

        # mjr_uploadTexture addresses both the input and context by the same
        # index. Only the last slot needs real pixels in this temporary spec.
        spec = mj.MjSpec()
        texid = context.ntexture
        for index in range(texid):
            spec.add_texture(name=f"slot{index}", type=mj.mjtTexture.mjTEXTURE_2D,
                             builtin=mj.mjtBuiltin.mjBUILTIN_FLAT, width=1, height=1)

        def store(name, data):
            spec.assets[name] = data
            return name

        filename = _texture(item, "preview", store)
        spec.add_texture(name="surface", type=mj.mjtTexture.mjTEXTURE_2D, file=filename)
        source = spec.compile()
        # The renderer owns and releases these GL names when it closes.
        context.texture[texid] = glGenTextures(1)
        context.textureType[texid] = source.tex_type[texid]
        context.ntexture += 1
        mj.mjr_uploadTexture(source, context, texid)
        roles = context.mat_texid.reshape(-1, self.model.mat_texid.shape[1])
        roles[matid, :] = -1
        roles[matid, mj.mjtTextureRole.mjTEXROLE_RGB] = texid
        context.mat_texrepeat.reshape(-1, 2)[matid] = surface.get("texrepeat", (1., 1.))
        context.mat_texuniform[matid] = surface.get("texuniform", False)
        self._textures[key] = matid, texid
        return matid, texid

    def set_lighting(self, lighting):
        lamps = lighting["lights"]
        if len(lamps) > len(self.scene.lights):
            raise ValueError("Too many lights for the preview renderer")
        self.scene.nlight = len(lamps)
        for light, values in zip(self.scene.lights, _lights(lighting)):
            light.type = getattr(mj.mjtLightType, "mjLIGHT_" + values["type"].upper())
            light.id = light.texid = -1
            light.headlight = False
            light.castshadow = values["castshadow"]
            light.range = 10.
            spot = values["type"] == "spot"
            light.cutoff = values["cutoff"]
            light.exponent = values["exponent"]
            light.softness = .2 if spot else 0.
            light.attenuation[:] = (1., 0., 0.)
            light.intensity = values["intensity"]
            light.bulbradius = values["bulbradius"]
            for key in ("pos", "dir", "ambient", "diffuse", "specular"):
                getattr(light, key)[:] = values[key]
        return _lighting_issues(lighting)

    def _box(self, position, size, color):
        scene = self.scene
        if scene.ngeom >= scene.maxgeom:
            raise ValueError("Too many background props for the preview renderer")
        geom = scene.geoms[scene.ngeom]
        mj.mjv_initGeom(geom, mj.mjtGeom.mjGEOM_BOX, np.asarray(size) * .5,
                        position, np.eye(3).ravel(), [*color, 1.])
        geom.category = mj.mjtCatBit.mjCAT_DECOR
        geom.segid = -1
        scene.ngeom += 1
        return geom

    def _backdrop(self, color):
        # A frame-local backdrop just inside the far plane needs no extra
        # textures, no readback of depth/segmentation and no postprocessing.
        camera = self.scene.camera[0]
        distance = .98 * camera.frustum_far
        forward, up = camera.forward, camera.up
        half = max(abs(camera.frustum_top), abs(camera.frustum_bottom))
        if not camera.orthographic:
            half *= distance / camera.frustum_near
        panel = self._box(camera.pos + forward * distance, [8*half, 4*half, .0001*distance],
                          color)
        panel.mat[:] = np.column_stack((np.cross(forward, up), up, -forward))
        panel.specular = 0.
        panel.emission = 1.

    def set_background(self, background):
        # The new rooms already have walls, floor and ceiling. A second plane
        # can intersect the room when a wrist camera has a short far plane.
        props = background.get("props", ())
        if not background.get("room_version"):
            self._backdrop(background["color"])
        available = self.scene.maxgeom - self.scene.ngeom
        for prop in props[:available]:
            geom = self._box(prop["position"], prop["size"], _prop_color(background, prop))
            if "rotation" in prop:
                geom.mat[:] = _rotation(prop["rotation"])
        if len(props) > available:
            return [f"background truncated to {available}/{len(props)} props by preview maxgeom"]
        if background["type"] in ("image", "hdri"):
            return [f"background.{background['type']} approximated by a solid color in preview"]
        return _room_issues(props)

    def set_materials(self, materials):
        missing = {item["target"] for item in materials}
        untextured = False
        for geom in self.scene.geoms[:self.scene.ngeom]:
            if geom.objtype != mj.mjtObj.mjOBJ_GEOM:
                continue
            name = self.model.geom(geom.objid).name
            body = self.model.body(self.model.geom_bodyid[geom.objid]).name
            targets = {"*", name, body, name.partition("/")[0], body.partition("/")[0]}
            if "desk" in targets or any(_matches("table", name, name) for name in targets):
                targets.add("table")
            missing.difference_update(targets)
            item = next((m for m in reversed(materials) if m["target"] in targets), None)
            if item:
                surface = _surface(item)
                geom.rgba[:3] = item["color"]
                geom.shininess = surface["shininess"]
                geom.specular = surface["specular"]
                geom.matid = geom.texid = -1
                if item.get("texture") or item.get("preset"):
                    slots = self._upload(item, surface)
                    if slots is not None:
                        geom.matid, geom.texid = slots
                        geom.rgba[:3] = surface["rgba"][:3]
                        geom.texrepeat[:] = surface.get("texrepeat", (1., 1.))
                        geom.texuniform = surface.get("texuniform", False)
                    else:
                        untextured = True
        issues = _material_issues(materials)
        issues.extend(f"materials.{name} did not match a visible instance" for name in sorted(missing))
        if untextured:
            issues.append("materials.texture approximated by solid color without a free GPU slot")
        return issues
