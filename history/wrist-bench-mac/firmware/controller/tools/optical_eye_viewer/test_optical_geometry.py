"""Host-only geometry checks: integration, observability and conditional depth.

These tests do not validate the actual aperture, installation or optical accuracy.
"""
import math
import sys
import time
import unittest

from optical_geometry import OpticalGeometry, circle_rectangle_area, estimate_position


def numeric_area(cx, cy, radius, rect, steps=20000):
    """Independent midpoint slice quadrature, used only to verify the area formula."""
    x0, x1, y0, y1 = rect
    width = (x1 - x0) / steps
    total = 0.0
    for i in range(steps):
        x = x0 + (i + .5) * width
        if abs(x - cx) >= radius:
            continue
        height = math.sqrt(radius * radius - (x - cx) ** 2)
        total += max(0.0, min(y1, cy + height) - max(y0, cy - height))
    return width * total


def codes_from_sources(sources, geometry=None):
    geometry = geometry or OpticalGeometry()
    entries = []
    for i, (x, y, z) in enumerate(sources):
        response = geometry.forward(x / z, y / z)
        entries.append({"id": i + 1, "present": True, "u": response["u"], "v": response["v"]})
    return {"valid": True, "near_rail_fraction_abcd": [0] * 4, "ids": entries}


class GeometryTests(unittest.TestCase):
    def test_exact_area_limits(self):
        self.assertAlmostEqual(circle_rectangle_area(0, 0, 2, -3, 3, -3, 3), 4 * math.pi)
        self.assertAlmostEqual(circle_rectangle_area(0, 0, 2, 0, 3, 0, 3), math.pi)
        self.assertEqual(circle_rectangle_area(0, 0, 10, -1, 1, -1, 1), 4)
        self.assertEqual(circle_rectangle_area(0, 0, 1, 2, 3, 2, 3), 0)

    def test_area_against_independent_quadrature(self):
        for cx, cy, rect in [(0.7, -0.3, (-2.36, -.14, .14, 2.36)),
                             (-1.2, .8, (.14, 2.36, -2.36, -.14)),
                             (.1, -1.4, (-2.36, -.14, -2.36, -.14))]:
            self.assertAlmostEqual(circle_rectangle_area(cx, cy, 3.5, *rect),
                                   numeric_area(cx, cy, 3.5, rect), delta=2e-6)

    def test_center_is_a_real_plateau(self):
        geometry = OpticalGeometry()
        for slope_x, slope_y in [(0, 0), (math.tan(math.radians(2)), 0), (.02, -.02)]:
            response = geometry.forward(slope_x, slope_y)
            self.assertAlmostEqual(response["u"], 0, places=12)
            self.assertAlmostEqual(response["v"], 0, places=12)
        self.assertEqual(geometry.inverse(0, 0)["reason"], "center_ambiguous")
        self.assertAlmostEqual(geometry.dead_zone_radius_mm, 3.5 - math.sqrt(2) * 2.36)

    def test_sign_and_observable_roundtrip(self):
        geometry = OpticalGeometry()
        self.assertLess(geometry.forward(.2, 0)["u"], 0)
        self.assertLess(geometry.forward(0, .2)["v"], 0)
        for x, y in [(.14, 0), (0, -.16), (.2, -.1), (-.12, .24), (-.25, -.2)]:
            response = geometry.forward(x, y)
            inverse = geometry.inverse(response["u"], response["v"])
            self.assertTrue(inverse["valid"], inverse)
            self.assertAlmostEqual(inverse["tangent_slopes"][0], x, delta=1e-6)
            self.assertAlmostEqual(inverse["tangent_slopes"][1], y, delta=1e-6)

    def test_wider_search_keeps_edge_observability_guards(self):
        wide, previous = OpticalGeometry(), OpticalGeometry(max_angle_deg=25)
        for degrees in (28,30,35):
            slope = math.tan(math.radians(degrees))
            response = wide.forward(slope,0)
            self.assertFalse(previous.inverse(response['u'],response['v'])['valid'])
            result = wide.inverse(response['u'],response['v'])
            self.assertTrue(result['valid'],result)
            self.assertAlmostEqual(result['incidence_deg'],degrees,places=5)
            self.assertFalse(result['oblique_correction_applied'])
            self.assertLess(result['pupil_overlap_fraction'],1)
        response = wide.forward(math.tan(math.radians(40)),0)
        self.assertFalse(wide.inverse(response['u'],response['v'])['valid'])

    def test_equal_range_midpoint_is_not_lamp_range(self):
        midpoint, baseline = [15, -2, 150], 60
        tangent = [1, 0, -.1]  # perpendicular to the chosen midpoint
        length = math.sqrt(sum(x * x for x in tangent))
        tangent = [x / length for x in tangent]
        sources = [[midpoint[j] + sign * baseline / 2 * tangent[j] for j in range(3)]
                   for sign in (-1, 1)]
        result = estimate_position(codes_from_sources(sources), baseline)
        self.assertTrue(result["valid"], result)
        for actual, expected in zip(result["xyz_mm"], midpoint):
            self.assertAlmostEqual(actual, expected, delta=2e-4)
        self.assertAlmostEqual(result["distance_mm"], math.sqrt(sum(x * x for x in midpoint)), delta=2e-4)
        self.assertFalse(result["calibrated"])
        self.assertGreater(result["near_field_aperture_scale_fraction"], 0)
        self.assertAlmostEqual(result["near_field_aperture_scale_fraction"],
                               3.9 / min(source[2] for source in sources), delta=1e-8)
        self.assertEqual(result["origin"], "aperture_center")
        self.assertEqual(result["separation_deg"], result["angular_separation_deg"])

    def test_diagonal_clipping_does_not_invent_unique_direction(self):
        geometry = OpticalGeometry()
        # With only one quadrant clipped, u and v are equal: the measurement
        # has only one independent coordinate for two unknown shadow offsets.
        for slopes in [(.1, .1), (.1, .067), (-.2, -.2)]:
            response = geometry.forward(*slopes)
            inverse = geometry.inverse(response["u"], response["v"])
            self.assertFalse(inverse["valid"], inverse)
            self.assertNotIn("ray", inverse)

    def test_invalid_inputs_never_keep_drawable_xyz(self):
        normal = codes_from_sources([[-30, 0, 150], [30, 0, 150]])
        cases = [(normal, 0, "invalid_baseline"),
                 ({"valid": False, "reason": "saturated"}, 60, "saturated"),
                 ({"valid": False, "reason": "stale"}, 60, "stale"),
                 ({"valid": True, "ids": []}, 60, "need_two_ids"),
                 ({**normal, "near_rail_fraction_abcd": None}, 60, "invalid_direction"),
                 ({**normal, "near_rail_fraction_abcd": [0, .01, 0, 0]}, 60, "saturated"),
                 ({**normal, "ids": [{"id": []}]}, 60, "need_two_ids"),
                 ({**normal, "ids": normal["ids"] * 2}, 60, "need_two_ids"),
                 (codes_from_sources([[0, 0, 150], [30, 0, 150]]), 60, "center_ambiguous"),
                 (codes_from_sources([[30, 0, 150], [30.1, 0, 150]]), 60, "separation_too_small"),
                 (normal, 1, "near_field_outside_model")]
        for code, baseline, expected in cases:
            result = estimate_position(code, baseline)
            self.assertFalse(result["valid"], result)
            self.assertEqual(result["reason"], expected)
            self.assertNotIn("xyz_mm", result)
            self.assertNotIn("distance_mm", result)
        self.assertFalse(OpticalGeometry().inverse(float("nan"), 0)["valid"])
        self.assertFalse(OpticalGeometry().inverse(.999, 0)["valid"])

    def test_tilt_cannot_be_detected_from_two_bearings(self):
        baseline, distance = 60, 200
        angle = math.radians(30)
        sources = [[sign * baseline / 2 * math.cos(angle), 0,
                    distance + sign * baseline / 2 * math.sin(angle)] for sign in (-1, 1)]
        result = estimate_position(codes_from_sources(sources), baseline)
        self.assertTrue(result["valid"], result)
        # A tilted real pair violates the equal-range assumption. The wrong
        # depth remains observationally possible; expose the assumption rather
        # than claiming the software can detect or correct this ambiguity.
        self.assertGreater(abs(result["distance_mm"] - distance), 10)
        self.assertIn("equal_lamp_ranges", result["assumption"])


if __name__ == "__main__":
    started = time.perf_counter()
    result = unittest.main(exit=False)
    print(f"Host geometry checks elapsed: {time.perf_counter() - started:.3f} s; no hardware validation.")
    sys.exit(not result.result.wasSuccessful())
