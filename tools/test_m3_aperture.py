import unittest

import numpy as np
from PIL import Image

import milli_sim
from engine.visual_profile import revision
from tools.realism_extras import validate_apertures
from tools.study_m3_aperture import aperture, aperture_response, specimen


class Guide(unittest.TestCase):
    def test_common_window_ignores_distant_changes_and_keeps_signed_differences(self):
        image = Image.new("RGB", (40, 30))
        changed = image.copy()
        changed.putpixel((1, 1), (255, 255, 255))
        changed.putpixel((22, 11), (0, 6, 0))
        changed.putpixel((10, 9), (0, 0, 5))
        data = {"width": 40, "records": [
            {"aperture": {"bounds_px": [11, 10, 19, 20], "extent_px": [8, 10]}},
            {"aperture": {"bounds_px": [10, 9, 20, 21], "extent_px": [10, 12]}},
        ]}
        response = aperture_response(data, (image, changed))
        self.assertEqual(response["box_xyxy_exclusive"], [8, 7, 23, 24])
        self.assertEqual(response["pairs"], [{
            "indices": [0, 1], "width_delta_px": 2, "pixels_changed": 2,
            "pixels_over_5": 1, "max_channel_delta": 6,
        }])
        with self.assertRaises(ValueError):
            aperture_response(data, (image,))

    def test_repeated_frame_and_invalid_state_are_rejected(self):
        with milli_sim.session():
            from fastener.guide import ALLOW
            records = []
            for i, key in enumerate(ALLOW):
                _, _, row = specimen(key, 36700)
                size = aperture(row["lens"], **row["fixture"], radius=row["render_radius_mm"], width=1600)
                row.update(file=key+".png", pixels=f"{i:064x}", aperture=size, projection_error_px=0., arm_error=0.)
                records.append(row)
        data = dict(cell="04", layout="fixture", camera="right_wrist", width=1600, samples=16,
                    visual_profile=revision("reference", None, cell="04"), records=records)
        self.assertEqual(validate_apertures(data), [1600, 1200])
        records[0]["pixels"] = records[1]["pixels"]
        with self.assertRaisesRegex(ValueError, "bore"):
            validate_apertures(data)
        records[0]["pixels"] = "a"*64
        for row in records:
            row["state"] = "foreign"
        with self.assertRaisesRegex(ValueError, "bore"):
            validate_apertures(data)

    def test_physical_and_direct_camera_kit_agree(self):
        with milli_sim.session():
            from fastener.capture import objects
            from fastener.guide import ALLOW
            nominal = None
            for key, radial_um in ALLOW.items():
                m, _, record = specimen(key, 36700)
                self.assertEqual(objects(m)["clearance"], radial_um/1000.)
                self.assertAlmostEqual(record["physical"]["diameter_mm"], 3 + radial_um*.002, places=6)
                current = [record[k] for k in ("fixture", "lens", "state")]
                if nominal is None:
                    nominal = current
                self.assertEqual(nominal, current)
                aperture(record["lens"], **record["fixture"], radius=record["render_radius_mm"], width=1600)
            from fastener.capture import guide_clearance
            wall = next(i for i in range(m.ngeom) if m.geom(i).name.startswith("wall"))
            m.geom_pos[wall, :2] *= 1.01
            with self.assertRaisesRegex(ValueError, "concentric"):
                guide_clearance(m)

    def test_plane_and_pixel_pitch(self):
        lens = dict(xyz=[0., 0., .09995], R=np.eye(3), K=[400., 400., 319.5, 239.5])
        for w in (640, 1280):
            result = aperture(lens, [0., 0., 0.], np.eye(3), 1.5, w)
            np.testing.assert_allclose(result["extent_px"], np.full(2, 12*w/640))
        for center in ([.6, 0., 0.], [0., 0., .2]):
            with self.assertRaises(ValueError):
                aperture(lens, center, np.eye(3), 1.5, 640)
