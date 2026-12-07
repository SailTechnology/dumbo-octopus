"""Causal CV Kalman display tracking, with explicit delayed measurement time.

The optical eye is fixed and the IMU moves with the lamps. Without calibrated
IMU/marker/eye frame alignment, IMU vectors cannot be added to eye-frame motion.
Only rotation/acceleration magnitudes adapt noise here; acceleration is never
integrated. This is neither a calibrated pose filter nor tilt compensation.

All public times are seconds on the same board clock. A window fit is assigned
to its approximate window CENTER, not its newest sample. Outputs stay at that
time: no default extrapolation hides the fitting window's delay. Covariances
are tuning diagnostics, not calibrated accuracy bounds; fits overlap in time.
"""
from __future__ import annotations

import copy
import math


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _vector(value, size):
    return isinstance(value, (list, tuple)) and len(value) == size and all(_finite(x) for x in value)


def _norm(value):
    return math.sqrt(sum(x * x for x in value))


class _CVTrack:
    """Independent position/velocity blocks, joint innovation gate, Joseph update."""
    def __init__(self, dimensions, acceleration_sigma, velocity_sigma):
        self.dimensions = dimensions
        self.acceleration_sigma = acceleration_sigma
        self.velocity_sigma = velocity_sigma
        self.clear()

    def clear(self):
        self.time = None
        self.values = self.velocities = self.covariance = None
        self.last_result = None
        self.candidate = None
        self.candidate_count = 0
        self.adaptive_q = 1.0

    def _initialize(self, measurement, timestamp, variance, reacquired=False):
        self.time = timestamp
        self.values = list(measurement)
        self.velocities = [0.0] * self.dimensions
        self.covariance = [[r, 0.0, self.velocity_sigma ** 2] for r in variance]
        self.candidate = None
        self.candidate_count = 0
        self.adaptive_q = 1.0
        return self._result(True, "reacquired" if reacquired else "initialized", 0.0, True)

    def _result(self, valid, reason, innovation, updated):
        result = {"valid": valid, "reason": reason, "updated": updated,
                  "innovation_nis": innovation, "sample_time_s": self.time}
        if valid:
            result.update(values=list(self.values), velocity=list(self.velocities),
                          variance=[p[0] for p in self.covariance])
        self.last_result = copy.deepcopy(result)
        return result

    def update(self, measurement, timestamp, variance, process_factor, window_s):
        if self.time is None:
            return self._initialize(measurement, timestamp, variance)
        dt = timestamp - self.time
        if abs(dt) <= 1e-9:
            # Re-polling a cached fit must not reduce covariance or increase
            # the candidate count as if new optical information had arrived.
            result = copy.deepcopy(self.last_result)
            result["updated"] = False
            return result
        if dt < 0:
            self.clear()
            return {"valid": False, "reason": "time_reversed", "updated": False}
        overlap = max(1.0, min(10.0, window_s / dt))
        variance = [r * overlap for r in variance]
        q = self.acceleration_sigma ** 2 * process_factor * self.adaptive_q
        for j, (p00, p01, p11) in enumerate(self.covariance):
            self.values[j] += dt * self.velocities[j]
            self.covariance[j] = [p00 + 2 * dt * p01 + dt * dt * p11 + q * dt ** 4 / 4,
                                  p01 + dt * p11 + q * dt ** 3 / 2,
                                  p11 + q * dt * dt]
        self.time = timestamp
        innovation = [z - p for z, p in zip(measurement, self.values)]
        nis = sum(e * e / max(1e-15, p[0] + r)
                  for e, p, r in zip(innovation, self.covariance, variance))
        gate = 16.0 if self.dimensions == 2 else 20.0
        if nis > gate:
            if self.candidate is not None:
                agreement = sum((x - y) ** 2 / max(r, 1e-15)
                                for x, y, r in zip(measurement, self.candidate, variance))
                self.candidate_count = self.candidate_count + 1 if agreement <= 9 * self.dimensions else 1
            else:
                self.candidate_count = 1
            self.candidate = list(measurement)
            if self.candidate_count >= 3:
                return self._initialize(measurement, timestamp, variance, reacquired=True)
            # Prediction stays INTERNAL. No stale or rejected point is exposed
            # as a valid new optical position while waiting for reacquisition.
            return self._result(False, "innovation_outlier", nis, True)
        self.candidate = None
        self.candidate_count = 0
        soft_gate = 3.0 * self.dimensions
        robust_factor = max(1.0, min(4.0, nis / soft_gate))
        self.adaptive_q = .8 * self.adaptive_q + .2 * max(1.0, min(4.0, nis / self.dimensions))
        for j, (e, p, r) in enumerate(zip(innovation, self.covariance, variance)):
            r *= robust_factor
            p00, p01, p11 = p
            denominator = p00 + r
            k0, k1 = p00 / denominator, p01 / denominator
            self.values[j] += k0 * e
            self.velocities[j] += k1 * e
            # Joseph form avoids losing positive covariance to subtraction.
            a = 1 - k0
            self.covariance[j] = [max(1e-15, a * a * p00 + k0 * k0 * r),
                                  a * (p01 - k1 * p00) + k0 * k1 * r,
                                  max(1e-15, p11 - 2 * k1 * p01 + k1 * k1 * p00 + k1 * k1 * r)]
        result = self._result(True, "ok", nis, True)
        result["overlap_noise_factor"] = overlap
        result["robust_noise_factor"] = robust_factor
        return result


class TrackingFilter:
    """Independent 2D per-ID and 3D nominal-position display filters.

    update(codes, position, sample_time_s=..., window_end_s=..., now_s=...,
           session_key=(device_id, boot_id, generation), imu={...})

    imu fields: gyro_rps[3], accel_mps2[3], age_s, fresh, sample_time_s.
    IMU sample_time_s also uses the BOARD clock. It is a motion cue, not a
    synchronous external-pose observation. reset() is safe on disconnect.
    """
    def __init__(self, *, stale_s=1.5):
        if not _finite(stale_s) or stale_s <= 0:
            raise ValueError("stale_s must be positive")
        self.stale_s = stale_s
        self._directions = {i: _CVTrack(2, .8, .5) for i in (1, 2)}
        self._position = _CVTrack(3, 500.0, 150.0)
        self._session = None
        self._last_time = None
        self.reset_reason = "initial"

    def reset(self, reason="reset"):
        for track in self._directions.values():
            track.clear()
        self._position.clear()
        self._last_time = None
        self.reset_reason = str(reason)

    @staticmethod
    def _imu_quality(imu, now_s, window_s):
        result = {"used": False, "mode": "motion_magnitude_only", "reason": "missing_or_stale",
                  "process_noise_factor": 1.0, "depth_noise_factor": 1.0,
                  "extrinsic_calibrated": False, "tilt_corrected": False,
                  "acceleration_integrated": False}
        if not isinstance(imu, dict) or imu.get("fresh") is not True:
            return result
        age, stamp = imu.get("age_s"), imu.get("sample_time_s")
        if not _finite(age) or not 0 <= age <= .5 or not _finite(stamp) or not 0 <= now_s - stamp <= .5:
            return result
        gyro, accel = imu.get("gyro_rps"), imu.get("accel_mps2")
        if not _vector(gyro, 3) or not _vector(accel, 3):
            return result
        rate, acceleration_magnitude = _norm(gyro), _norm(accel)
        if rate > 50 or acceleration_magnitude > 200:
            result["reason"] = "invalid_magnitude"
            return result
        # The norm is invariant to unknown frame rotation. |a|-g is only an
        # activity indicator, not gravity-corrected translational acceleration.
        activity = abs(acceleration_magnitude - 9.80665)
        proxy = rate * window_s
        result.update(used=True, reason="motion_cue", gyro_norm_rps=rate,
                      accel_norm_mps2=acceleration_magnitude, accel_activity_mps2=activity,
                      rate_times_window_rad=proxy,
                      process_noise_factor=1 + min(8.0, rate / .25 + activity),
                      depth_noise_factor=1 + min(9.0, (proxy / .10) ** 2))
        return result

    @staticmethod
    def _direction_variance(entry):
        snr = entry.get("amplitude_to_uncertainty")
        snr = snr if _finite(snr) and snr > 0 else 12.0
        # First-order normalized-difference error with equal independent
        # channel errors is (1+u²)/SNR². Floors and overlap inflation make this
        # a conservative tuning model; it is not measured angular covariance.
        return [max(.006 ** 2, min(.30 ** 2, (1 + entry[q] ** 2) / snr ** 2)) for q in ("u", "v")]

    @staticmethod
    def _position_variance(position, imu):
        distance = _norm(position["xyz_mm"])
        separation = position.get("separation_deg")
        separation = separation if _finite(separation) and separation > 0 else 10.0
        condition = 1.0
        diagnostics = position.get("direction_diagnostics")
        if isinstance(diagnostics, list):
            conditions = [d.get("jacobian_condition") for d in diagnostics if isinstance(d, dict)]
            condition = max([v for v in conditions if _finite(v)] or [1.0])
        conditioning = max(1.0, min(3.0, condition / 5.0))
        lateral_sigma = max(3.0, distance * .03) * conditioning
        depth_sigma = max(8.0, distance * .08 * max(1.0, 20.0 / separation)) * conditioning
        return [lateral_sigma ** 2, lateral_sigma ** 2,
                depth_sigma ** 2 * imu["depth_noise_factor"]]

    def _invalid(self, reason, timing=None, imu=None):
        self.reset(reason)
        return {"codes": {"valid": False, "reason": reason, "ids": []},
                "position": {"valid": False, "reason": reason},
                "timing": timing or {}, "imu": imu or {"used": False},
                "filter": "cv_kalman", "calibrated": False}

    def update(self, codes, position, *, sample_time_s, window_end_s, now_s, session_key, imu=None):
        if not all(_finite(v) for v in (sample_time_s, window_end_s, now_s)) or not 0 <= sample_time_s <= window_end_s <= now_s + 1e-6:
            return self._invalid("invalid_time")
        window_s = max(0.0, 2 * (window_end_s - sample_time_s))
        timing = {"sample_time_s": sample_time_s, "window_end_s": window_end_s,
                  "output_time_s": sample_time_s, "now_s": now_s,
                  "measurement_age_s": now_s - sample_time_s,
                  "transport_age_s": max(0.0, now_s - window_end_s),
                  "window_center_delay_s": window_end_s - sample_time_s,
                  "prediction_s": 0.0, "clock": "board_seconds",
                  "measurement_time_basis": "approximate_fit_window_center"}
        quality = self._imu_quality(imu, now_s, window_s)
        if now_s - window_end_s > self.stale_s:
            return self._invalid("stale", timing, quality)
        if session_key != self._session:
            self.reset("session_changed")
            self._session = copy.deepcopy(session_key)
        if self._last_time is not None:
            if sample_time_s < self._last_time - 1e-9:
                return self._invalid("time_reversed", timing, quality)
            if sample_time_s - self._last_time > self.stale_s:
                self.reset("sample_gap")
        self._last_time = sample_time_s
        if not isinstance(codes, dict) or not codes.get("valid"):
            reason = codes.get("reason", "no_measurement") if isinstance(codes, dict) else "no_measurement"
            return self._invalid(reason, timing, quality)
        rails = codes.get("near_rail_fraction_abcd", [])
        if not isinstance(rails, (list, tuple)) or any(not _finite(v) or v > 0 for v in rails):
            return self._invalid("saturated", timing, quality)
        entries = codes.get("ids")
        if not isinstance(entries, list):
            return self._invalid("invalid_codes", timing, quality)
        result_codes = copy.deepcopy(codes)
        result_codes.update(filtered=True, filter="cv_kalman", ids=[])
        raw_present = set()
        updates = []
        for identifier in (1, 2):
            matches = [e for e in entries if isinstance(e, dict) and e.get("id") == identifier]
            entry = copy.deepcopy(matches[0]) if len(matches) == 1 else {"id": identifier, "present": False}
            track = self._directions[identifier]
            if (not entry.get("present") or not all(_finite(entry.get(q)) and abs(entry[q]) < 1 for q in ("u", "v"))):
                track.clear()
                entry.update(present=False, u=None, v=None, tracking={"valid": False, "reason": "id_missing"})
            else:
                raw_present.add(identifier)
                observation = [entry["u"], entry["v"]]
                tracking = track.update(observation, sample_time_s, self._direction_variance(entry),
                                        quality["process_noise_factor"], window_s)
                updates.append(tracking.get("updated", False))
                entry.update(raw_u=observation[0], raw_v=observation[1], raw_present=True, tracking=tracking)
                if tracking["valid"]:
                    entry["u"], entry["v"] = tracking["values"]
                    if any(abs(entry[q]) >= 1 for q in ("u", "v")):
                        track.clear()
                        entry.update(present=False, u=None, v=None,
                                     tracking={"valid": False, "reason": "outside_direction_range"})
                else:
                    entry.update(present=False, u=None, v=None)
            result_codes["ids"].append(entry)
        result_position = {"valid": False, "reason": "need_two_ids"}
        if raw_present != {1, 2}:
            self._position.clear()
        elif not isinstance(position, dict) or not position.get("valid"):
            self._position.clear()
            result_position["reason"] = position.get("reason", "no_position") if isinstance(position, dict) else "no_position"
        elif not _vector(position.get("xyz_mm"), 3) or position["xyz_mm"][2] <= 0:
            self._position.clear()
            result_position["reason"] = "invalid_position"
        else:
            observation = position["xyz_mm"]
            tracking = self._position.update(observation, sample_time_s, self._position_variance(position, quality),
                                             quality["process_noise_factor"], window_s)
            updates.append(tracking.get("updated", False))
            if tracking["valid"] and tracking["values"][2] > 0:
                result_position = copy.deepcopy(position)
                result_position.update(raw_xyz_mm=list(observation), xyz_mm=tracking["values"],
                    distance_mm=_norm(tracking["values"]), filtered=True, filter="cv_kalman",
                    tracking=tracking, calibrated=False, tilt_corrected=False,
                    depth_trust="reduced_during_rotation" if quality["depth_noise_factor"] > 1.5 else "conditional_uncalibrated")
            else:
                result_position = {"valid": False, "reason": tracking["reason"], "tracking": tracking}
        timing["measurement_reused"] = bool(updates) and not any(updates)
        return {"codes": result_codes, "position": result_position, "timing": timing, "imu": quality,
                "filter": "cv_kalman", "calibrated": False,
                "warning": "滤波只减少显示波动；未标定斜射、外参和等距假设造成的偏差不会因此消失。"}
