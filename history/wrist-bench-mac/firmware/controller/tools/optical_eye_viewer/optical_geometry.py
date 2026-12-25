"""Uncalibrated air/parallel-ray aperture model for the two-LED bench demo.

Eye coordinates: origin at the aperture center, x right, y up, z towards the
incoming light; the sensor plane is at z=-gap. Physical quadrant order is
A (bottom right), B (top right), C (top left), D (bottom left).
A source on the right shifts the circular illuminated footprint to the LEFT.

The D7 aperture covers the complete PDA5927 at normal incidence. Consequently a
finite central region has exactly u=v=0 and has no unique inverse. This module
rejects that plateau, weak Jacobians, out-of-domain rays and small separations.

The model ignores the 0.6 mm hole thickness, finite source distance, refraction,
channel gain differences, nonuniform irradiance and reflections. Its conditional
two-lamp depth is NOT an independently measured 3D position or calibrated angle.
"""
from functools import lru_cache
import math


MODEL = "nominal_air_equal_range"
WARNING = ("未标定的名义空气薄孔模型；假设两灯到眼等距、连线垂直中点视线。"
           "倾斜无法由本次两条视线排除；孔厚、近场、通道差异及反射会产生偏差。")


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _unit(vector):
    length = math.sqrt(sum(value * value for value in vector))
    return [value / length for value in vector]


def _quadrant_area(x, y, radius):
    """Signed integral over the rectangle from (0,0) to (x,y) inside a disk."""
    sign = (-1 if x < 0 else 1) * (-1 if y < 0 else 1)
    a, b = min(abs(x), radius), min(abs(y), radius)
    if not a or not b:
        return 0.0
    if a * a + b * b <= radius * radius:
        return sign * a * b
    boundary = min(a, math.sqrt(max(0.0, radius * radius - b * b)))

    def primitive(t):
        return .5 * (t * math.sqrt(max(0.0, radius * radius - t * t)) +
                     radius * radius * math.asin(max(-1.0, min(1.0, t / radius))))

    return sign * (b * boundary + primitive(a) - primitive(boundary))


def circle_rectangle_area(cx, cy, radius, x0, x1, y0, y1):
    """Exact area, in mm², of a disk intersecting an axis-aligned rectangle."""
    if radius <= 0 or x1 <= x0 or y1 <= y0:
        return 0.0
    x0, x1, y0, y1 = x0 - cx, x1 - cx, y0 - cy, y1 - cy
    area = (_quadrant_area(x1, y1, radius) - _quadrant_area(x0, y1, radius) -
            _quadrant_area(x1, y0, radius) + _quadrant_area(x0, y0, radius))
    return max(0.0, min((x1 - x0) * (y1 - y0), area))


def _singular_values(jacobian):
    a, b, c, d = jacobian
    trace = a * a + b * b + c * c + d * d
    determinant = (a * d - b * c) ** 2
    largest2 = .5 * (trace + math.sqrt(max(0.0, trace * trace - 4 * determinant)))
    smallest2 = determinant / largest2 if largest2 > 0 else 0.0
    return math.sqrt(smallest2), math.sqrt(largest2)


class OpticalGeometry:
    """Local inverse of the nominal PDA5927 circular-aperture area response.

    The configurable cone, 0.01/mm minimum Jacobian singular value, condition limit
    30 and 1% minimum quadrant fraction are explicit numerical guards, not a
    validated sensor field of view or an accuracy specification.
    """
    def __init__(self, aperture_mm=7.0, gap_mm=3.9, max_angle_deg=45.0):
        if not all(_finite(x) and x > 0 for x in (aperture_mm, gap_mm)):
            raise ValueError("aperture and sensor-to-aperture gap must be positive")
        self.aperture_mm, self.gap_mm = float(aperture_mm), float(gap_mm)
        self.radius = self.aperture_mm / 2
        self.side_mm, self.pitch_mm = 2.22, 2.5
        self.outer_mm = (self.side_mm + self.pitch_mm) / 2
        if not _finite(max_angle_deg) or not 5 <= max_angle_deg <= 60:
            raise ValueError('model search cone must be between 5 and 60 degrees')
        self.max_angle_deg = float(max_angle_deg)
        self.max_shadow_mm = self.gap_mm * math.tan(math.radians(max_angle_deg))
        self.minimum_singular_value = .01
        self.maximum_condition = 30.0
        self.dead_zone_radius_mm = max(0.0, self.radius - math.sqrt(2) * self.outer_mm)
        half = self.side_mm / 2
        self.rectangles = [(x - half, x + half, y - half, y + half)
                           for x, y in ((1.25, -1.25), (1.25, 1.25),
                                        (-1.25, 1.25), (-1.25, -1.25))]

    def shadow_response(self, cx, cy):
        areas = [circle_rectangle_area(cx, cy, self.radius, *rectangle)
                 for rectangle in self.rectangles]
        total = sum(areas)
        if total <= 1e-12:
            return None
        a, b, c, d = areas
        return {"u": (a + b - c - d) / total, "v": (b + c - a - d) / total,
                "areas_mm2": areas, "quadrant_fraction": [value / total for value in areas],
                "throughput_fraction": total / (4 * self.side_mm ** 2)}

    def forward(self, tangent_x, tangent_y):
        if not all(_finite(x) for x in (tangent_x, tangent_y)):
            return {"valid": False, "reason": "invalid_direction"}
        cx, cy = -self.gap_mm * tangent_x, -self.gap_mm * tangent_y
        response = self.shadow_response(cx, cy)
        if response is None:
            return {"valid": False, "reason": "outside_model"}
        return {"valid": True, "reason": "ok", **response, "shadow_mm": [cx, cy]}

    def _jacobian(self, cx, cy):
        h = 1e-4
        xp, xm = self.shadow_response(cx + h, cy), self.shadow_response(cx - h, cy)
        yp, ym = self.shadow_response(cx, cy + h), self.shadow_response(cx, cy - h)
        if any(response is None for response in (xp, xm, yp, ym)):
            return (0.0, 0.0, 0.0, 0.0)
        return ((xp["u"] - xm["u"]) / (2 * h), (yp["u"] - ym["u"]) / (2 * h),
                (xp["v"] - xm["v"]) / (2 * h), (yp["v"] - ym["v"]) / (2 * h))

    def inverse(self, u, v):
        failure = {"valid": False, "model": MODEL}
        if not all(_finite(x) for x in (u, v)):
            return dict(failure, reason="invalid_direction")
        if abs(u) >= .98 or abs(v) >= .98:
            return dict(failure, reason="outside_model")
        target_norm = math.hypot(u, v)
        if target_norm <= 1e-8 and _singular_values(self._jacobian(0, 0))[0] < self.minimum_singular_value:
            return dict(failure, reason="center_ambiguous", dead_zone_radius_mm=self.dead_zone_radius_mm)

        direction = (u / target_norm, v / target_norm) if target_norm else (1.0, 0.0)
        roots = []
        for radius in (.4, .8, 1.3, 1.8, 2.5, self.max_shadow_mm * .95):
            radius = min(radius, self.max_shadow_mm * .95)
            cx, cy = (radius * value for value in direction)
            for _ in range(32):
                response = self.shadow_response(cx, cy)
                if response is None:
                    break
                eu, ev = response["u"] - u, response["v"] - v
                error = math.hypot(eu, ev)
                if error < 1e-9:
                    break
                a, b, c, d = self._jacobian(cx, cy)
                det = a * d - b * c
                if abs(det) < 1e-12:
                    break
                dx, dy = (d * eu - b * ev) / det, (a * ev - c * eu) / det
                norm = math.hypot(dx, dy)
                if norm > .6:
                    dx, dy = dx * .6 / norm, dy * .6 / norm
                accepted = False
                for factor in (1, .5, .25, .125, .0625, .03125, .015625):
                    nx, ny = cx - factor * dx, cy - factor * dy
                    if math.hypot(nx, ny) > self.max_shadow_mm:
                        continue
                    candidate = self.shadow_response(nx, ny)
                    if candidate and math.hypot(candidate["u"] - u, candidate["v"] - v) < error:
                        cx, cy, accepted = nx, ny, True
                        break
                if not accepted:
                    break
            response = self.shadow_response(cx, cy)
            if response and math.hypot(response["u"] - u, response["v"] - v) < 1e-7:
                if all(math.hypot(cx - x, cy - y) > 1e-4 for x, y in roots):
                    roots.append((cx, cy))
        if not roots:
            return dict(failure, reason="outside_model")
        if len(roots) != 1:
            return dict(failure, reason="non_unique")
        cx, cy = roots[0]
        response = self.shadow_response(cx, cy)
        smallest, largest = _singular_values(self._jacobian(cx, cy))
        condition = largest / smallest if smallest else math.inf
        if smallest < self.minimum_singular_value or condition > self.maximum_condition:
            return dict(failure, reason="ill_conditioned", jacobian_min_per_mm=smallest,
                        jacobian_condition=condition if math.isfinite(condition) else None)
        if min(response["quadrant_fraction"]) < .01 or response["throughput_fraction"] < .25:
            return dict(failure, reason="outside_model")
        slopes = [-cx / self.gap_mm, -cy / self.gap_mm]
        incidence = math.atan(math.hypot(*slopes))
        # Diagnostic only: a thick circular hole clips the pupil at oblique
        # incidence. This scalar cannot correct the quadrant-dependent bias.
        nominal_hole_thickness_mm = .6
        shift = nominal_hole_thickness_mm * math.tan(incidence)
        d = min(2*self.radius, shift)
        overlap = (2*self.radius**2*math.acos(d/(2*self.radius)) -
                   .5*d*math.sqrt(max(0,4*self.radius**2-d*d))) / (math.pi*self.radius**2)
        return {"valid": True, "reason": "ok", "model": MODEL, "tangent_slopes": slopes,
                "incidence_deg":math.degrees(incidence), "max_angle_deg":self.max_angle_deg,
                "cosine_irradiance_factor":math.cos(incidence), "pupil_overlap_fraction":overlap,
                "oblique_correction_applied":False,
                "ray": _unit([*slopes, 1.0]), "shadow_mm": [cx, cy],
                "jacobian_min_per_mm": smallest, "jacobian_condition": condition,
                "quadrant_fraction": response["quadrant_fraction"],
                "throughput_fraction": response["throughput_fraction"]}


@lru_cache(maxsize=8)
def _geometry(aperture_mm, gap_mm, max_angle_deg):
    return OpticalGeometry(aperture_mm, gap_mm, max_angle_deg)


def estimate_position(code_result, baseline_mm, aperture_mm=7.0, gap_mm=3.9,
                      minimum_separation_deg=5.0, max_angle_deg=45.0):
    """Conditional LED-pair midpoint in eye coordinates, using an equal-range assumption.

    For angular separation delta, midpoint range is B/(2*tan(delta/2)); the
    individual lamp range is B/(2*sin(delta/2)). Tilt is unobservable here.
    Invalid results deliberately omit xyz_mm and distance_mm to prevent stale
    display points. The caller supplies an explicit nominal or measured
    LED-center baseline; a nominal baseline does not establish calibration.
    """
    failure = {"valid": False, "model": MODEL, "warning": WARNING}
    if not _finite(baseline_mm) or baseline_mm <= 0:
        return dict(failure, reason="invalid_baseline")
    failure["baseline_mm"] = float(baseline_mm)
    if not all(_finite(x) and x > 0 for x in (aperture_mm, gap_mm, minimum_separation_deg)):
        return dict(failure, reason="invalid_geometry")
    if not isinstance(code_result, dict) or not code_result.get("valid"):
        return dict(failure, reason=code_result.get("reason", "need_two_ids")
                    if isinstance(code_result, dict) else "need_two_ids")
    rails = code_result.get("near_rail_fraction_abcd", [])
    if not isinstance(rails, (list, tuple)):
        return dict(failure, reason="invalid_direction")
    if any(not _finite(value) or value > 0 for value in rails):
        return dict(failure, reason="saturated")
    entries = code_result.get("ids", [])
    if not isinstance(entries, list):
        return dict(failure, reason="need_two_ids")
    ids = {}
    for entry in entries:
        if not isinstance(entry, dict) or not isinstance(entry.get("id"), int):
            continue
        identifier = entry["id"]
        if isinstance(identifier, bool) or identifier not in (1, 2):
            continue
        if identifier in ids:
            return dict(failure, reason="need_two_ids")
        ids[identifier] = entry
    if not all(i in ids and ids[i].get("present") for i in (1, 2)):
        return dict(failure, reason="need_two_ids")
    geometry = _geometry(float(aperture_mm), float(gap_mm), float(max_angle_deg))
    directions = [geometry.inverse(ids[i].get("u"), ids[i].get("v")) for i in (1, 2)]
    for i, direction in enumerate(directions):
        if not direction["valid"]:
            return dict(failure, reason=direction["reason"], invalid_id=i + 1,
                        direction_diagnostics=direction)
    first, second = [direction["ray"] for direction in directions]
    dot = max(-1.0, min(1.0, sum(x * y for x, y in zip(first, second))))
    cross = [first[1] * second[2] - first[2] * second[1],
             first[2] * second[0] - first[0] * second[2],
             first[0] * second[1] - first[1] * second[0]]
    separation = math.atan2(math.sqrt(sum(x * x for x in cross)), dot)
    separation_deg = math.degrees(separation)
    failure["separation_deg"] = separation_deg
    failure["angular_separation_deg"] = separation_deg
    if separation_deg < minimum_separation_deg:
        return dict(failure, reason="separation_too_small")
    distance = baseline_mm / (2 * math.tan(separation / 2))
    lamp_range = baseline_mm / (2 * math.sin(separation / 2))
    if not all(math.isfinite(value) for value in (distance, lamp_range)):
        return dict(failure, reason="invalid_baseline")
    midpoint_ray = _unit([x + y for x, y in zip(first, second)])
    nearest_z = lamp_range * min(first[2], second[2])
    if nearest_z < 10 * gap_mm:
        return dict(failure, reason="near_field_outside_model")
    # For a point source at z relative to the aperture, the sensor is at -gap,
    # so its footprint radius is R*(1+gap/z). This reports the ignored radius
    # increase, NOT a position error bar or a finite-distance correction.
    near_field_scale = gap_mm / nearest_z
    return {"valid": True, "reason": "ok", "model": MODEL, "warning": WARNING,
            "xyz_mm": [distance * value for value in midpoint_ray], "distance_mm": distance,
            "baseline_mm": float(baseline_mm), "separation_deg": separation_deg,
            "angular_separation_deg": separation_deg,
            "separation_rad": separation, "rays": [first, second],
            "tangent_slopes": [direction["tangent_slopes"] for direction in directions],
            "direction_diagnostics": directions, "aperture_mm": float(aperture_mm),
            "gap_mm": float(gap_mm), "near_field_aperture_scale_fraction": near_field_scale,
            "max_angle_deg":float(max_angle_deg),
            "oblique_incidence":any(d['incidence_deg'] > 25 for d in directions),
            "oblique_correction_applied":False,
            "origin": "aperture_center",
            "assumption": "equal_lamp_ranges_and_baseline_perpendicular_to_midpoint_ray",
            "calibrated": False}
