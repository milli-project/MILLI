"""Geometric checks on the reference M3 export. No renderer or physics steps."""

import os
import unittest
from collections import defaultdict
from contextlib import closing
from types import SimpleNamespace
from unittest.mock import Mock, patch

import mujoco as mj
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from shapely import Point, Polygon, area, box, is_valid, polygons, union_all

import milli_sim


def groups(mesh):
    vertices, faces = mesh[:2]
    points = np.asarray(vertices)
    by_size = defaultdict(list)
    for face in faces:
        by_size[len(face)].append(face)
    for ids in by_size.values():
        indices = np.asarray(ids)
        xyz = points[indices]
        local = xyz - xyz[:, :1]
        normals = np.cross(local, np.roll(local, -1, axis=1)).sum(axis=1) * 0.5
        yield indices, xyz, normals


def horizontal(mesh, z, sign=1):
    """Independent XY union on a single plane, retaining winding and duplicate coverage checks."""
    layers = []
    for _, xyz, normals in groups(mesh):
        select = np.max(abs(xyz[:, :, 2] - z), axis=1) < 2e-6
        if np.any(select):
            if sign and not np.all(sign * normals[select, 2] > 0):
                raise AssertionError(f"Inverted or collapsed facet at z={z} mm")
            layers.append(polygons(xyz[select, :, :2]))
    # Surface slabs share exact vertex indices. Mesh joins contain separate
    # tooth segments with numerically coincident edges.
    return coverage(layers, grid_size=1e-9 if len(mesh) == 2 else None)


def coverage(layers, grid_size=None):
    parts = np.concatenate(layers)
    if not np.all(is_valid(parts)):
        raise AssertionError("Self-intersecting projected polygon")
    # Shared cut points of neighbouring tooth triangles differ by roundoff.
    merged = union_all(parts, grid_size=grid_size)
    if abs(float(area(parts).sum()) - merged.area) > 2e-6:
        raise AssertionError("Projected surface has overlapping faces")
    return merged


def opening(m, prefix):
    """Measure the apothem from each actual wall, independent of surface triangulation."""
    from fastener.capture import geom_mesh

    angles = np.arange(64) * (2 * np.pi / 64)
    axes = np.column_stack([np.cos(angles), np.sin(angles)])
    verts = np.stack([geom_mesh(m, m.geom(f"{prefix}{k}").id)[0] for k in range(64)])
    radii = np.einsum("ijk,ik->ij", verts[:, :, :2], axes).min(axis=1)
    np.testing.assert_allclose(radii, radii[0], rtol=0, atol=2e-6)
    corners = angles + np.pi / 64
    polygon = Polygon(np.column_stack([np.cos(corners), np.sin(corners)]) * radii[0] / np.cos(np.pi / 64))
    return polygon, axes, radii


class Surfaces(unittest.TestCase):
    def check_shell(self, mesh, euler):
        vertices, faces = mesh[:2]
        vertices = np.asarray(vertices)
        self.assertTrue(np.isfinite(vertices).all())
        size = len(vertices)
        edges, upward = [], []
        volume = 0
        for ids, xyz, normals in groups(mesh):
            self.assertTrue(np.all((ids >= 0) & (ids < size)))
            edges.append((ids * size + np.roll(ids, -1, axis=1)).ravel())
            magnitude = np.linalg.norm(normals, axis=1)
            self.assertTrue(np.all(magnitude > 1e-11))
            warp = np.einsum("ijk,ik->ij", xyz - xyz[:, :1], normals / magnitude[:, None])
            self.assertLess(np.abs(warp).max(), 1e-7)
            volume += np.sum(xyz[:, 0] * normals) / 3
            if len(mesh) == 3 and np.any(normals[:, 2] > 1e-9):
                upward.append(polygons(xyz[normals[:, 2] > 1e-9, :, :2]))
        # A reverse mate *and* a unique directed edge are both necessary.
        direct = np.concatenate(edges)
        i, j = divmod(direct, size)
        self.assertEqual(len(np.unique(direct)), len(direct))
        np.testing.assert_array_equal(np.sort(direct), np.sort(j * size + i))
        graph = coo_matrix((np.ones(len(i)), (i, j)), shape=(size, size))
        self.assertEqual(connected_components(graph, directed=False, return_labels=False), 1)
        self.assertEqual(size - len(direct) // 2 + len(faces), euler)
        self.assertGreater(volume, 0)
        if len(mesh) == 3:
            self.assertEqual(len(mesh[2]), len(faces))
            self.assertEqual(set(mesh[2]), {0, 1, 2, 3})
            return coverage(upward)

    def check_plugs(self, mesh, mouths):
        # One polygonal, recessed, blind hex bottom per opening. Compare centres
        # independently, without relying on the mesh builder's ordering.
        rings = np.array([np.asarray(ring.coords)[:-1] for ring in mouths])
        centres = rings.mean(axis=1)
        radii = np.linalg.norm(rings - centres[:, None], axis=2)
        np.testing.assert_allclose(radii - radii[:, :1], 0, atol=1e-8)
        bottoms = np.array([np.asarray(mesh[0])[list(face)] for face in mesh[1] if len(face) == 36])
        self.assertEqual(len(bottoms), len(rings))
        delta = centres[:, None] - bottoms.mean(axis=1)[None, :, :2]
        closest = np.linalg.norm(delta, axis=2).argmin(axis=1)
        self.assertEqual(len(np.unique(closest)), len(rings))
        aligned = bottoms[closest]
        np.testing.assert_allclose(aligned.mean(axis=1)[:, :2], centres, atol=1e-8)
        np.testing.assert_allclose(aligned[:, :, 2] + radii * 0.55, 0, atol=1e-8)
        self.assertGreater(aligned[:, :, 2].min(), np.min(np.asarray(mesh[0])[:, 2]))
        for centre, base, radius in zip(centres, aligned, radii[:, 0]):
            self.assertAlmostEqual(Polygon(base[:, :2]).boundary.distance(Point(centre)), 0.42 * radius)
        return centres, radii[:, 0]

    def check_seat(self, m, kit, radial):
        from fastener.capture import join

        seat = kit["seat"]
        guide, axes, radii = opening(m, "wall")
        liner, _, lower = opening(m, "liner")
        self.assertAlmostEqual(radii[0], 1.5 + 0.001 * radial, places=6)
        self.assertAlmostEqual(lower[0], 1.54, places=6)
        exterior = box(-25, -25, 25, 25)
        pupil = guide.intersection(liner)
        projection = self.check_shell(seat, 0)
        self.assertLess(projection.symmetric_difference(exterior - pupil).area, 2e-6)

        lands = []
        for side in (-1, 1):
            for index in (0, 1):
                land = m.geom(f"land{side}_{index}")
                lo, hi = (land.pos - land.size) * 1000, (land.pos + land.size) * 1000
                self.assertAlmostEqual(hi[2], 0)
                lands.append(box(*lo[:2], *hi[:2]))
        support = union_all(lands)
        square = exterior - support
        self.assertAlmostEqual(square.area, 4.4**2)
        top = horizontal(seat, 0)
        mouths = [ring for ring in top.interiors if not Polygon(ring).contains(Point(0, 0))]
        self.assertEqual(len(mouths), 4)
        centres, small = self.check_plugs(seat, mouths)
        np.testing.assert_allclose(np.abs(centres), 15.3, atol=1e-7)
        np.testing.assert_allclose(small, 2.7, atol=1e-7)
        filled = union_all([top, *map(Polygon, mouths)])
        self.assertLess(filled.symmetric_difference(support).area, 2e-6)
        self.assertLess(horizontal(seat, -0.05).symmetric_difference(square - guide).area, 2e-6)
        self.assertLess(horizontal(seat, -16, -1).symmetric_difference(exterior - liner).area, 2e-6)
        step = horizontal(seat, -6, 1 if radii[0] > lower[0] else -1)
        self.assertLess(step.symmetric_difference(guide.symmetric_difference(liner)).area, 2e-6)

        # Verify each of the 64 faces of both bore sections, including direction.
        _, quads, normals = next(x for x in groups(seat) if x[0].shape[1] == 4)
        z = quads[:, :, 2]
        for upper, bottom, target in ((-0.05, -6, radii), (-6, -16, lower)):
            mask = np.isclose(z.max(axis=1), upper) & np.isclose(z.min(axis=1), bottom)
            xy = quads[mask, :, :2]
            self.assertEqual(len(xy), 64)
            direction = normals[mask, :2]
            direction /= np.linalg.norm(direction, axis=1)[:, None]
            ids = np.argmax(-direction @ axes.T, axis=1)
            np.testing.assert_array_equal(np.sort(ids), np.arange(64))
            np.testing.assert_allclose(direction, -axes[ids], atol=1e-7)
            depth = np.einsum("ijk,ik->ij", xy, axes[ids])
            np.testing.assert_allclose(depth - target[ids, None], 0, atol=2e-6)

        # The thread export is a collection of clipped end faces on separate
        # solids. Only the top caps may change. Compare their visible union to
        # an independent intersection in the plane of the physical joint.
        raw = join(m, "female")
        # The historical rounded export has an almost collinear sliver.
        # Use only its footprint. Check winding on the finished visible cut.
        before = horizontal(raw, -6, sign=0)
        after = horizontal(kit["internal"], -6)
        self.assertGreater(before.intersection(step).area, 0.04)
        self.assertLess(after.intersection(step).area, 1e-6)
        self.assertLess(after.symmetric_difference(before.intersection(pupil)).area, 1e-6)

        def remainder(pair):
            points = np.asarray(pair[0])[np.asarray(pair[1])]
            return points[np.max(abs(points[:, :, 2] + 6), axis=1) > 2e-6]

        np.testing.assert_array_equal(remainder(raw), remainder(kit["internal"]))

    def test_closed_coupons_and_runouts_across_all_five_guides(self):
        with milli_sim.session(), patch.dict(os.environ, MILLI_VISUAL_PROFILE="reference"):
            from fastener.capture import objects
            from fastener.guide import ALLOW, compile_bore

            for key, radial in ALLOW.items():
                with self.subTest(key=key):
                    model, _ = compile_bore(key)
                    kit = objects(model)
                    self.check_seat(model, kit, radial)
                    if key == "nominal":
                        from fastener.surfaces import coupon

                        with self.assertRaisesRegex(ValueError, "Inconsistent guide"):
                            coupon(model, kit["clearance"] + 0.03)
                        self.check_shell(kit["root_mesh"], 2)
                        self.check_plate(model, kit["plate"])

    def check_plate(self, model, plate):
        from fastener.appearance import _PLATE_CENTER

        bounds = box(-164, -139.5, 164, 139.5)
        self.assertLess(self.check_shell(plate, 2).symmetric_difference(bounds).area, 2e-6)
        self.assertLess(horizontal(plate, -8, -1).symmetric_difference(bounds).area, 2e-6)
        top = horizontal(plate, 0)
        centres, radii = self.check_plugs(plate, top.interiors)
        grid = centres / 25
        np.testing.assert_allclose(grid, np.rint(grid), atol=1e-8)
        self.assertTrue(np.all(np.abs(grid) < [6.1, 4.1]))
        corners = np.all(np.isclose(abs(grid), [6, 4]), axis=1)
        self.assertEqual(corners.sum(), 4)
        np.testing.assert_allclose(radii, np.where(corners, 5.43, 3.28), atol=1e-8)
        self.assertEqual(set(np.rint(grid[:, 0])), set(range(-6, 7)))
        self.assertEqual(set(np.rint(grid[:, 1])), set(range(-4, 5)))

        # Test support footprints from the independently evaluated MuJoCo pose.
        data = mj.MjData(model)
        mj.mj_forward(model, data)
        for name in ("support", "feed_base", "rack_column"):
            geom, body = model.geom(name), data.geom(name)
            centre = body.xpos * 1000 - _PLATE_CENTER
            half = geom.size * 1000
            if name == "support":
                self.assertAlmostEqual(centre[2], half[1])
                self.assertTrue(top.contains(Point(centre[:2])))
                self.assertGreater(top.boundary.distance(Point(centre[:2])), half[0])
            else:
                self.assertAlmostEqual(centre[2], half[2])
                xy = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * half[:2]
                footprint = Polygon(xy @ body.xmat.reshape(3, 3)[:2, :2].T + centre[:2])
                self.assertTrue(top.contains(footprint))

    def test_moved_supports_and_legacy_profile(self):
        with milli_sim.session(), closing(self.open_layout()) as env:
            from fastener.capture import objects

            for seed in (0, 19):
                with self.subTest(seed=seed), patch.dict(os.environ, MILLI_VISUAL_PROFILE="reference"):
                    env.reset(seed=seed)
                    m = env.native.a.m
                    self.check_plate(m, objects(m)["plate"])
            with patch.dict(os.environ, MILLI_VISUAL_PROFILE="legacy"):
                self.assertTrue({"seat", "plate", "root_mesh"}.isdisjoint(objects(m)))

    def test_desk_rebate_and_backing_do_not_fill_the_sockets(self):
        # Inspect the actual scene-builder commands without loading Blender.
        with milli_sim.session(), patch.dict(os.environ, MILLI_VISUAL_PROFILE="reference"):
            from fastener import appearance

            desk = Mock()
            plate = object()
            boxes = {}

            def block(frame, label, position, size, *args):
                self.assertEqual(frame, appearance._PLATE_CENTER)
                half = np.asarray(size) * 0.5
                boxes[label] = SimpleNamespace(lo=position - half, hi=position + half)
                return boxes[label]

            scene = {
                "b": SimpleNamespace(data=SimpleNamespace(objects={"Desk": desk})),
                "box": block,
                "transform": lambda xyz: xyz,
                "cfg": {"C": appearance._PLATE_CENTER},
                "_machined": Mock(),
                "paint": Mock(),
                "light": Mock(),
                "tag": Mock(),
                "ins": None,
                "ink": None,
                "silk": None,
            }
            with patch.dict(vars(appearance), scene):
                appearance.bench({"plate": plate})
            cutout, backing = boxes["Table cutout"], boxes["Retainer"]
            modifier = desk.modifiers.new.return_value
            self.assertEqual(modifier.operation, "DIFFERENCE")
            self.assertIs(modifier.object, cutout)
            self.assertTrue(cutout.hide_render)
            self.assertIs(scene["_machined"].call_args.args[1], plate)
            self.assertGreater(cutout.hi[2], 0)
            self.assertTrue(np.all(cutout.lo <= backing.lo))
            self.assertTrue(np.all(cutout.hi >= backing.hi))
            self.assertEqual(backing.hi[2], -8)
            self.assertTrue(np.all(backing.lo[:2] <= [-164, -139.5]))
            self.assertTrue(np.all(backing.hi[:2] >= [164, 139.5]))

    @staticmethod
    def open_layout():
        from milli_layouts import task

        return task(4).open("proprio", "joint", horizon=1, hz=20)


if __name__ == "__main__":
    unittest.main()
