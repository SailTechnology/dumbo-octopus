"""Optical bearing / six-axis IMU error-state EKF (desktop, NumPy).

Frames: q_wxyz rotates body/IMU vectors into world; R_AB rotates B to A.
IMU acceleration is specific force, including +g at rest in a z-up frame.
The 15 right-multiplicative errors are [dp, dv, dtheta, dbg, dba].
All times are seconds on ONE board epoch. No XYZ-from-two-rays input exists.

An IMU sample is the interval-average measurement ending at time_s. Consecutive
sequence numbers and bounded dt are required. Delayed bearings are inserted at
their time_s, followed by replay of *all* later accepted bearings and IMU. This
corrects timestamp delay, not motion distortion within a demodulation window.
Optical windows are conservatively accepted only when they do not overlap a
previous accepted window from the same eye. Simultaneous IDs from the same eye
must be in one batch; separate eyes may arrive at different sample times.

References: Sola, Quaternion kinematics for the error-state Kalman filter,
arXiv:1711.02508. This implementation is not evidence of hardware calibration,
water/pressure qualification, global relocalization, or achieved accuracy.
"""
from __future__ import annotations

from collections import Counter
from dataclasses import dataclass, field
import copy
import math
from typing import Any

import numpy as np


def _vector(value, size, name):
    a = np.asarray(value, dtype=float)
    if a.shape != (size,) or not np.all(np.isfinite(a)):
        raise ValueError(f"{name} must contain {size} finite values")
    return a.copy()


def skew(v):
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def quaternion_multiply(a, b):
    w, x, y, z = a
    W, X, Y, Z = b
    return np.array([w*W-x*X-y*Y-z*Z, w*X+x*W+y*Z-z*Y,
                     w*Y-x*Z+y*W+z*X, w*Z+x*Y-y*X+z*W])


def quaternion_exp(theta):
    theta = np.asarray(theta, dtype=float)
    angle = float(np.linalg.norm(theta))
    if angle < 1e-8:
        q = np.r_[1. - angle*angle/8., theta*(.5-angle*angle/48.)]
    else:
        q = np.r_[math.cos(angle/2.), theta*(math.sin(angle/2.)/angle)]
    return q / np.linalg.norm(q)


def rotation_matrix(q):
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def _quaternion(value, name):
    q = _vector(value, 4, name)
    norm = float(np.linalg.norm(q))
    if norm < 1e-12 or abs(norm-1.) > .01:
        raise ValueError(f"{name} must be a unit quaternion (w,x,y,z)")
    return q/norm


def _positive(value, name):
    result = float(value)
    if not math.isfinite(result) or result <= 0:
        raise ValueError(f"{name} must be finite and positive")
    return result


def _integer(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, np.integer)):
        raise ValueError(f"{name} must be an integer")
    return int(value)


def tangent_basis(direction):
    axis = np.eye(3)[int(np.argmin(np.abs(direction)))]
    first = np.cross(direction, axis)
    first /= np.linalg.norm(first)
    return np.column_stack((first, np.cross(direction, first)))


@dataclass(frozen=True)
class FusionConfig:
    mode: str
    calibration_id: str
    eyes: dict
    beacons: dict
    gravity_world_mps2: np.ndarray
    accel_noise_density: float = .03
    gyro_noise_density: float = .003
    accel_bias_rw: float = .001
    gyro_bias_rw: float = .0001
    history_s: float = 4.
    max_imu_gap_s: float = .03
    gate_chi2: float = 9.210340371976184  # 99% chi-square, 2 degrees of freedom
    optical_timeout_s: float = 1.5
    max_bearing_correction_rad: float = .5
    attitude_mode: str = "joint"
    max_bearing_residual_rad: float = math.pi

    @classmethod
    def from_dict(cls, data):
        if not isinstance(data, dict):
            raise ValueError("fusion config must be a dictionary")
        mode = data.get("mode")
        if mode not in ("moving_eyes", "moving_beacons"):
            raise ValueError("mode must be moving_eyes or moving_beacons")
        calibration_id = data.get("calibration_id")
        if not isinstance(calibration_id, str) or not calibration_id.strip():
            raise ValueError("explicit calibration_id is required")
        eyes, beacons = {}, {}
        for eye_id, eye in data.get("eyes", {}).items():
            if eye.get("calibrated") is not True:
                raise ValueError(f"eye {eye_id}: verified extrinsic calibration required")
            p_key, q_key = (("p_body_m", "q_body_eye_wxyz") if mode == "moving_eyes"
                            else ("p_world_m", "q_world_eye_wxyz"))
            eyes[str(eye_id)] = {"p": _vector(eye.get(p_key), 3, p_key),
                                 "R": rotation_matrix(_quaternion(eye.get(q_key), q_key))}
            if "gain_generations" in eye:
                generations = eye["gain_generations"]
                if not isinstance(generations, list) or not generations:
                    raise ValueError("gain_generations must be a nonempty list")
                eyes[str(eye_id)]["gain_generations"] = set(generations)
        p_key = "position_world_m" if mode == "moving_eyes" else "position_body_m"
        for beacon_id, beacon in data.get("beacons", {}).items():
            beacons[str(beacon_id)] = _vector(beacon.get(p_key), 3, p_key)
        if not eyes or not beacons:
            raise ValueError("at least one explicit eye extrinsic and beacon coordinate required")
        gravity = _vector(data.get("gravity_world_mps2"), 3, "gravity_world_mps2")
        if not 1. < np.linalg.norm(gravity) < 20.:
            raise ValueError("gravity must be explicit and in m/s^2")
        noise = data.get("noise", {})
        kwargs = {}
        for key in ("accel_noise_density", "gyro_noise_density", "accel_bias_rw", "gyro_bias_rw"):
            kwargs[key] = _positive(noise.get(key, getattr(cls, key)), key)
        for key in ("history_s", "max_imu_gap_s", "gate_chi2", "optical_timeout_s",
                    "max_bearing_correction_rad", "max_bearing_residual_rad"):
            if key == "max_bearing_residual_rad" and isinstance(data.get(key), bool):
                raise ValueError("max_bearing_residual_rad must be an angle, not a boolean")
            kwargs[key] = _positive(data.get(key, getattr(cls, key)), key)
        kwargs["attitude_mode"] = data.get("attitude_mode", "joint")
        if kwargs["attitude_mode"] not in ("joint", "imu_relative"):
            raise ValueError("attitude_mode must be joint or imu_relative")
        if kwargs["max_bearing_residual_rad"] > math.pi:
            raise ValueError("max_bearing_residual_rad cannot exceed pi")
        if kwargs["history_s"] < kwargs["max_imu_gap_s"]:
            raise ValueError("history_s must cover at least one IMU interval")
        return cls(mode, calibration_id, eyes, beacons, gravity, **kwargs)


@dataclass
class _State:
    time_s: float
    p: np.ndarray
    v: np.ndarray
    q: np.ndarray
    bg: np.ndarray
    ba: np.ndarray
    P: np.ndarray
    last_optical_time_s: float | None = None
    last_mode: str = "imu_prediction"
    optical_rank: int = 0
    optical_singular_values: tuple = ()
    omega_body: np.ndarray = field(default_factory=lambda: np.zeros(3))
    optical_noise: list = field(default_factory=list)

    def clone(self):
        return copy.deepcopy(self)


class _ReplayConflict(RuntimeError):
    """Reject a new delayed update rather than silently discard old factors."""


class InertialFusion:
    """One continuously propagated state across all visibility combinations.

    initialize requires an independently supplied initial pose, velocity, bias
    estimate and uncertainty. It is not an optical initialization/PnP solver.
    Errors, flags and returns are JSON-safe; invalid samples never silently
    become fake zeros or interpolated measurements.
    """
    def __init__(self, config: FusionConfig):
        if not isinstance(config, FusionConfig):
            raise TypeError("config must be FusionConfig.from_dict(...)")
        self.config = config
        self.state = None
        self.rejection_counts = Counter()
        self.accepted_imu_count = 0
        self.accepted_bearing_count = 0
        self.accepted_batch_count = 0
        self.replay_count = 0
        self.needs_reinitialize = False
        self.epoch = None
        self.last_sequence = None
        self._imus = []
        self._states = []
        self._events = []
        self._base = None
        self._pruned = False
        self._next_event_id = 0
        self._last_input_mode = "imu_prediction"
        self._eye_input_valid = {}
        self._eye_latest = {}
        self._accepted_by_eye_beacon = Counter()
        self._rejected_by_eye_beacon = Counter()

    def initialize(self, *, time_s, p_m, v_mps, q_wxyz, bg_rps, ba_mps2,
                   covariance_std, epoch):
        time_s = float(time_s)
        if not math.isfinite(time_s):
            raise ValueError("initial time_s must be finite")
        if (epoch is None or isinstance(epoch, (dict, list, bool))
                or (isinstance(epoch, (int, float)) and not math.isfinite(epoch))):
            raise ValueError("explicit scalar epoch is required")
        std = _vector(covariance_std, 15, "covariance_std")
        if np.any(std <= 0):
            raise ValueError("all initial standard deviations must be positive")
        state = _State(time_s, _vector(p_m, 3, "p_m"), _vector(v_mps, 3, "v_mps"),
                       _quaternion(q_wxyz, "q_wxyz"), _vector(bg_rps, 3, "bg_rps"),
                       _vector(ba_mps2, 3, "ba_mps2"), np.diag(std*std))
        self.__init__(self.config)
        self.state = state
        self._base = state.clone()
        self.epoch = epoch
        return self.snapshot()

    def _reject(self, reason, count=1):
        self.rejection_counts[reason] += count
        return {"accepted": False, "reason": reason, "accepted_observations": 0}

    def _reject_observation(self, reason, observation):
        self._rejected_by_eye_beacon[(str(observation.get("eye_id", "")),
                                     str(observation.get("beacon_id", "")), reason)] += 1
        return self._reject(reason)

    def _record_eye_quality(self, time_s, source_eyes, accepted, unchanged_eyes=()):
        """Latest sensor quality is not rewound with the estimator history.

        A late accepted historical direction must not revive an eye that has
        since saturated or lost ID. Correlated-but-valid repeats leave the
        earlier independent information intact instead of counting it again.
        """
        grouped = {}
        for observation in accepted:
            grouped.setdefault(observation["eye_id"], []).append(observation)
        for eye_id in source_eyes-set(unchanged_eyes):
            if eye_id not in self.config.eyes:
                continue
            previous = self._eye_latest.get(eye_id)
            if previous is not None and time_s < previous["time_s"]-1e-10:
                continue
            observations = grouped.get(eye_id, [])
            self._eye_latest[eye_id] = {"time_s": time_s, "observations": observations}
            self._eye_input_valid[eye_id] = (time_s, bool(observations))

    def push_imu(self, sample):
        if self.state is None:
            return self._reject("not_initialized")
        if self.needs_reinitialize:
            return self._reject("needs_reinitialize")
        try:
            t = float(sample["time_s"])
            accel = _vector(sample["accel_mps2"], 3, "accel_mps2")
            gyro = _vector(sample["gyro_rps"], 3, "gyro_rps")
            seq = _integer(sample["sequence"], "sequence")
            epoch = sample["epoch"]
            if not math.isfinite(t) or seq < 0:
                raise ValueError("invalid time or sequence")
        except (ValueError, TypeError, KeyError):
            return self._reject("invalid_imu")
        if epoch != self.epoch:
            self.needs_reinitialize = True
            return self._reject("imu_epoch_changed")
        dt = t-self.state.time_s
        if self.last_sequence is not None and seq <= self.last_sequence:
            return self._reject("imu_duplicate_or_reordered")
        if dt <= 0:
            # A first sample at initialization time is an anchor, not an interval.
            if abs(dt) < 1e-10 and self.last_sequence is None:
                self.last_sequence = seq
                return {"accepted": True, "anchor_only": True}
            return self._reject("imu_bad_time")
        if self.last_sequence is not None and seq != self.last_sequence+1:
            self.needs_reinitialize = True
            return self._reject("imu_sequence_gap")
        if dt > self.config.max_imu_gap_s+1e-10:
            self.needs_reinitialize = True
            return self._reject("imu_time_gap")
        imu = {"time_s": t, "accel": accel, "gyro": gyro, "sequence": seq}
        self._propagate(self.state, imu, dt)
        self.state.time_s = t
        self._imus.append(imu)
        self._states.append(self.state.clone())
        self.last_sequence = seq
        self.accepted_imu_count += 1
        self._prune()
        return {"accepted": True, "time_s": t}

    def _propagate(self, state, imu, dt):
        if dt <= 1e-12:
            return
        f = imu["accel"]-state.ba
        w = imu["gyro"]-state.bg
        state.omega_body = w.copy()
        qmid = quaternion_multiply(state.q, quaternion_exp(w*dt/2.))
        R = rotation_matrix(qmid)
        a = R@f+self.config.gravity_world_mps2
        state.p += state.v*dt+.5*a*dt*dt
        state.v += a*dt
        state.q = quaternion_multiply(state.q, quaternion_exp(w*dt))
        state.q /= np.linalg.norm(state.q)
        F = np.zeros((15, 15))
        F[0:3, 3:6] = np.eye(3)
        F[3:6, 6:9] = -R@skew(f)
        F[3:6, 12:15] = -R
        F[6:9, 6:9] = -skew(w)
        F[6:9, 9:12] = -np.eye(3)
        Fdt = F*dt
        phi = np.eye(15)+Fdt+.5*(Fdt@Fdt)
        half_phi = np.eye(15)+.5*Fdt+.125*(Fdt@Fdt)
        Qc = np.zeros((15, 15))
        for start, density in ((3, self.config.accel_noise_density),
                               (6, self.config.gyro_noise_density),
                               (9, self.config.gyro_bias_rw),
                               (12, self.config.accel_bias_rw)):
            Qc[start:start+3, start:start+3] = np.eye(3)*density*density
        # Simpson quadrature of Phi(tau) Qc Phi(tau)^T is positive semidefinite.
        Qd = dt/6.*(Qc+4.*half_phi@Qc@half_phi.T+phi@Qc@phi.T)
        state.P = phi@state.P@phi.T+Qd
        state.P = .5*(state.P+state.P.T)
        state.time_s += dt

    def _prune(self):
        cutoff = self.state.time_s-self.config.history_s
        count = 0
        while count < len(self._states) and self._states[count].time_s < cutoff:
            count += 1
        if count:
            self._base = self._states[count-1].clone()
            self._states = self._states[count:]
            self._imus = self._imus[count:]
            self._events = [e for e in self._events if e["time_s"] > self._base.time_s+1e-10]
            self._pruned = True

    def _predict_bearing(self, state, eye_id, beacon_id):
        from fusion_geometry import bearing_ray
        eye, beacon = self.config.eyes[eye_id], self.config.beacons[beacon_id]
        R = rotation_matrix(state.q)
        ray = bearing_ray(self.config.mode, state.p, R, eye, beacon)
        dz = np.zeros((3, 15))
        if self.config.mode == "moving_eyes":
            body_ray = R.T@(beacon-state.p)
            dz[:, :3] = -eye["R"].T@R.T
            dz[:, 6:9] = eye["R"].T@skew(body_ray)
        else:
            dz[:, :3] = eye["R"].T
            dz[:, 6:9] = -eye["R"].T@R@skew(beacon)
        distance = float(np.linalg.norm(ray))
        if distance < 1e-6:
            raise ValueError("beacon coincides with eye")
        direction = ray/distance
        basis = tangent_basis(direction)
        H = basis.T@(np.eye(3)-np.outer(direction, direction))/distance@dz
        return direction, basis, H

    def _prepare_observations(self, batch):
        observations = []
        seen = set()
        generations = {}
        mixed_eyes = set()
        raw = batch.get("observations")
        if not isinstance(raw, list):
            self._reject("invalid_bearing_batch")
            return []
        for item in raw:
            if not isinstance(item, dict):
                self._reject("invalid_bearing")
                continue
            eye_id = str(item.get("eye_id", ""))
            generation = item.get("gain_generation")
            if eye_id in generations and generations[eye_id] != generation:
                mixed_eyes.add(eye_id)
            generations[eye_id] = generation
            if item.get("gain_mixed", False) or batch.get("gain_mixed", False):
                mixed_eyes.add(eye_id)
        for item in raw:
            if not isinstance(item, dict):
                continue
            eye_id, beacon_id = str(item.get("eye_id", "")), str(item.get("beacon_id", ""))
            if eye_id not in self.config.eyes:
                self._reject_observation("unknown_eye", item)
                continue
            if beacon_id not in self.config.beacons:
                self._reject_observation("unknown_beacon", item)
                continue
            if item.get("saturated") is not False:
                self._reject_observation("saturated_or_unspecified", item)
                continue
            if item.get("calibrated") is not True:
                self._reject_observation("uncalibrated", item)
                continue
            if item.get("valid") is not True:
                self._reject_observation("invalid_direction", item)
                continue
            generation = item.get("gain_generation")
            if (eye_id in mixed_eyes or isinstance(generation, bool) or
                    not isinstance(generation, (int, str)) or generation == "" or
                    (isinstance(generation, int) and generation < 0)):
                self._reject_observation("gain_mixed_or_unknown", item)
                continue
            allowed = self.config.eyes[eye_id].get("gain_generations")
            if allowed is not None and generation not in allowed:
                self._reject_observation("gain_uncalibrated", item)
                continue
            if (eye_id, beacon_id) in seen:
                self._reject_observation("duplicate_eye_beacon", item)
                continue
            try:
                direction = _vector(item["direction_eye"], 3, "direction_eye")
                norm = float(np.linalg.norm(direction))
                if abs(norm-1.) > .01:
                    raise ValueError("direction is not a unit vector")
                sigma = _positive(item["sigma_rad"], "sigma_rad")
                if sigma < 1e-6 or sigma > math.pi:
                    raise ValueError("bearing uncertainty must be within [1e-6, pi] radians")
            except (KeyError, TypeError, ValueError):
                self._reject_observation("invalid_direction_or_sigma", item)
                continue
            seen.add((eye_id, beacon_id))
            observations.append({"eye_id": eye_id, "beacon_id": beacon_id,
                                 "direction": direction/norm, "sigma_rad": sigma,
                                 "gain_generation": generation})
        return observations

    def push_bearings(self, batch):
        if self.state is None:
            return self._reject("not_initialized")
        if self.needs_reinitialize:
            return self._reject("needs_reinitialize")
        try:
            t, start, end = (float(batch[k]) for k in ("time_s", "window_start_s", "window_end_s"))
            if not all(math.isfinite(x) for x in (t, start, end)) or not start <= t <= end:
                raise ValueError("invalid observation interval")
            epoch = batch["epoch"]
            timing_uncertainty = float(batch.get("timing_uncertainty_s", 0.))
            extra_window_sigma = float(batch.get("window_motion_sigma_rad", 0.))
            if not (math.isfinite(timing_uncertainty) and timing_uncertainty >= 0
                    and math.isfinite(extra_window_sigma) and extra_window_sigma >= 0):
                raise ValueError("invalid time or window uncertainty")
        except (KeyError, TypeError, ValueError):
            return self._reject("bearing_bad_time")
        if epoch != self.epoch:
            return self._reject("bearing_epoch_mismatch")
        if end > self.state.time_s+1e-9:
            return self._reject("bearing_future")
        if t < self._base.time_s-1e-9 or (self._pruned and t <= self._base.time_s+1e-9):
            return self._reject("bearing_too_old")
        if not isinstance(batch.get("observations"), list):
            return self._reject("invalid_bearing_batch")
        observations = self._prepare_observations(batch)
        source_eyes = {str(o.get("eye_id")) for o in batch.get("observations", []) if isinstance(o, dict)}
        if "eye_id" in batch:
            source_eyes.add(str(batch["eye_id"]))
        if not source_eyes:
            source_eyes = set(self.config.eyes)  # Explicit whole-rig loss report.
        candidate_eyes = {o["eye_id"] for o in observations}
        overlapping_eyes = set()
        for event in self._events:
            overlap = min(end, event["window_end_s"])-max(start, event["window_start_s"])
            same_eye = candidate_eyes.intersection(o["eye_id"] for o in event["observations"])
            if same_eye and (overlap > 1e-9 or abs(t-event["time_s"]) < 1e-9):
                overlapping_eyes.update(same_eye)
        independent_observations = []
        for observation in observations:
            if observation["eye_id"] in overlapping_eyes:
                self._reject_observation("overlapping_window", observation)
            else:
                independent_observations.append(observation)
        observations = independent_observations
        if not observations:
            self._record_eye_quality(t, source_eyes, [], unchanged_eyes=overlapping_eyes)
            return {"accepted": False, "reason": "overlapping_window" if overlapping_eyes else "no_valid_bearings",
                    "accepted_observations": 0, "overlapping_eyes": sorted(overlapping_eyes)}
        candidate = {"id": self._next_event_id, "time_s": t, "window_start_s": start,
                     "window_end_s": end, "observations": observations,
                     "timing_uncertainty_s": timing_uncertainty,
                     "extra_window_sigma": extra_window_sigma}
        events = sorted(self._events+[candidate], key=lambda e: (e["time_s"], e["id"]))
        try:
            replayed_state, history, new_result = self._replay(events, candidate["id"])
        except (_ReplayConflict, np.linalg.LinAlgError):
            self._record_eye_quality(t, source_eyes, [], unchanged_eyes=overlapping_eyes)
            return self._reject("delayed_replay_conflict")
        accepted = new_result.get("observations", [])
        self._record_eye_quality(t, source_eyes, accepted, unchanged_eyes=overlapping_eyes)
        if not accepted:
            return {"accepted": False, "reason": new_result.get("reason", "innovation_rejected"),
                    "accepted_observations": 0}
        candidate["observations"] = accepted
        self._events = events
        self.state, self._states = replayed_state, history
        self._next_event_id += 1
        self.accepted_batch_count += 1
        self.accepted_bearing_count += len(accepted)
        for observation in accepted:
            self._accepted_by_eye_beacon[(observation["eye_id"], observation["beacon_id"])] += 1
        self.replay_count += int(t < self.state.time_s-1e-9)
        self._last_input_mode = self.state.last_mode
        self._prune()
        return {"accepted": True, "accepted_observations": len(accepted),
                "time_s": t, "innovation_nis": new_result.get("nis", []),
                "mode": self._visibility_mode(accepted),
                "overlapping_eyes": sorted(overlapping_eyes),
                "later_accepted_batches_replayed": sum(e["time_s"] > t for e in self._events)}

    def _replay(self, events, new_id):
        # Rewind to the last checkpoint STRICTLY before the new factor. Older
        # accepted factors are already represented there; every later factor is
        # replayed. This bounds ordinary update cost by observation delay rather
        # than by the full history buffer (important for 800 Hz desktop input).
        new_time = next(event["time_s"] for event in events if event["id"] == new_id)
        checkpoint = -1
        for j, historical_state in enumerate(self._states):
            if historical_state.time_s < new_time-1e-10:
                checkpoint = j
            else:
                break
        if checkpoint >= 0:
            state = self._states[checkpoint].clone()
            states = self._states[:checkpoint+1]
            events = [event for event in events if event["time_s"] > state.time_s+1e-10]
            imus = self._imus[checkpoint+1:]
        else:
            state, states, imus = self._base.clone(), [], self._imus
        i, result = 0, {}
        for imu in imus:
            while i < len(events) and events[i]["time_s"] <= imu["time_s"]+1e-10:
                event = events[i]
                self._propagate(state, imu, max(0., event["time_s"]-state.time_s))
                state.time_s = event["time_s"]
                update = self._update(state, event, gate=(event["id"] == new_id))
                if event["id"] == new_id:
                    result = update
                i += 1
            self._propagate(state, imu, max(0., imu["time_s"]-state.time_s))
            state.time_s = imu["time_s"]
            states.append(state.clone())
        # A bearing may arrive at the initialization anchor before any IMU.
        while i < len(events):
            event = events[i]
            if abs(event["time_s"]-state.time_s) > 1e-9:
                raise RuntimeError("internal history interval missing")
            update = self._update(state, event, gate=(event["id"] == new_id))
            if event["id"] == new_id:
                result = update
            i += 1
        return state, states, result

    @staticmethod
    def _visibility_mode(observations):
        eyes = {o["eye_id"] for o in observations}
        beacons = {o["beacon_id"] for o in observations}
        if not observations:
            return "imu_prediction"
        if len(eyes) == 1:
            return "single_eye_single_beacon" if len(beacons) == 1 else "single_eye_multiple_beacons"
        if len(beacons) == 1:
            return "multiple_eyes_same_beacon"
        pairs = [(o["eye_id"], o["beacon_id"]) for o in observations]
        shared = any(sum(pair[1] == beacon for pair in pairs) > 1 for beacon in beacons)
        return "multiple_eyes_multiple_beacons" if shared else "multiple_eyes_different_beacons"

    def _update(self, state, event, gate):
        accepted, Hs, residuals, variances, nis_values, noise_details = [], [], [], [], [], []
        for observation in event["observations"]:
            try:
                predicted, basis, H = self._predict_bearing(state, observation["eye_id"], observation["beacon_id"])
            except ValueError:
                if gate:
                    self._reject_observation("degenerate_geometry", observation)
                else:
                    raise _ReplayConflict("accepted factor became geometrically invalid")
                continue
            measured = observation["direction"]
            dot = float(np.clip(predicted@measured, -1., 1.))
            tangent = measured-dot*predicted
            sine = float(np.linalg.norm(tangent))
            angle = math.atan2(sine, dot)
            if angle > self.config.max_bearing_residual_rad:
                if gate:
                    self._reject_observation("bearing_residual_limit", observation)
                else:
                    raise _ReplayConflict("accepted factor left its configured direction limit")
                continue
            if angle > math.pi-.01:
                if gate:
                    self._reject_observation("antipodal_direction", observation)
                else:
                    raise _ReplayConflict("accepted factor became antipodal")
                continue
            residual = basis.T@tangent*(angle/sine if sine > 1e-10 else 1.)
            angular_rate = float(np.linalg.norm(H[:, :3]@state.v+H[:, 6:9]@state.omega_body))
            duration = event["window_end_s"]-event["window_start_s"]
            window_sigma = angular_rate*duration/math.sqrt(12.)
            timing_sigma = angular_rate*event.get("timing_uncertainty_s", 0.)
            variance = (observation["sigma_rad"]**2 + window_sigma**2 + timing_sigma**2
                        + event.get("extra_window_sigma", 0.)**2)
            S = H@state.P@H.T+np.eye(2)*variance
            nis = float(residual@np.linalg.solve(S, residual))
            if gate and nis > self.config.gate_chi2:
                self._reject_observation("innovation_gate", observation)
                continue
            accepted.append(observation)
            Hs.append(H)
            residuals.append(residual)
            variances.extend([variance, variance])
            nis_values.append(nis)
            noise_details.append({"eye_id": observation["eye_id"], "beacon_id": observation["beacon_id"],
                                  "effective_sigma_rad": math.sqrt(variance),
                                  "measurement_sigma_rad": observation["sigma_rad"],
                                  "window_motion_sigma_rad": window_sigma,
                                  "timing_sigma_rad": timing_sigma})
        if not accepted:
            return {"observations": [], "reason": "innovation_rejected"}
        H, residual, V = np.vstack(Hs), np.concatenate(residuals), np.diag(variances)
        S = H@state.P@H.T+V
        K = np.linalg.solve(S, H@state.P).T
        if self.config.attitude_mode == "imu_relative":
            # Consider-state (Schmidt) update: pose starts from the independently
            # measured fixture orientation; only the same raw IMU propagates q.
            # Optical data must not rotate q or alter gyro bias and thereby
            # rotate future propagation. Keep the complete H, P and cross terms:
            # attitude uncertainty still contributes to S and to position error.
            # Joseph covariance below is valid for this constrained gain; simply
            # discarding attitude Jacobian columns would understate uncertainty.
            K[6:12, :] = 0.
        dx = K@residual
        if np.linalg.norm(dx[6:9]) > self.config.max_bearing_correction_rad:
            if not gate:
                raise _ReplayConflict("replayed factor requires global relocalization")
            for observation in accepted:
                self._reject_observation("correction_outside_linearization", observation)
            return {"observations": [], "reason": "correction_outside_linearization"}
        identity = np.eye(15)
        A = identity-K@H
        # Joseph form avoids losing covariance PSD in nearly degenerate geometry.
        P = A@state.P@A.T+K@V@K.T
        state.p += dx[:3]
        state.v += dx[3:6]
        state.q = quaternion_multiply(state.q, quaternion_exp(dx[6:9]))
        state.q /= np.linalg.norm(state.q)
        state.bg += dx[9:12]
        state.ba += dx[12:15]
        reset = identity.copy()
        theta = dx[6:9]
        angle = float(np.linalg.norm(theta))
        cross = skew(theta)
        # Right SO(3) Jacobian: exact covariance reset for right attitude error.
        if angle < 1e-7:
            reset[6:9, 6:9] = np.eye(3)-.5*cross+cross@cross/6.
        else:
            reset[6:9, 6:9] = (np.eye(3)-(1-math.cos(angle))/angle**2*cross
                                         +(angle-math.sin(angle))/angle**3*(cross@cross))
        state.P = reset@P@reset.T
        state.P = .5*(state.P+state.P.T)
        state.last_optical_time_s = event["time_s"]
        state.last_mode = self._visibility_mode(accepted)
        singular = np.linalg.svd(H[:, np.r_[0:3, 6:9]], compute_uv=False)
        threshold = max(singular[0]*1e-6, 1e-10) if len(singular) else 1e-10
        state.optical_rank = int(np.count_nonzero(singular > threshold))
        state.optical_singular_values = tuple(float(v) for v in singular)
        state.optical_noise = noise_details
        return {"observations": accepted, "nis": nis_values}

    def snapshot(self):
        if self.state is None:
            return {"initialized": False, "mode": "unconfigured", "prediction_only": True,
                    "attitude_mode": self.config.attitude_mode,
                    "rejection_counts": dict(self.rejection_counts)}
        state = self.state
        age = None if state.last_optical_time_s is None else state.time_s-state.last_optical_time_s
        active_observations, measurement_times, eye_quality = [], [], {}
        for eye_id, latest in self._eye_latest.items():
            fresh = state.time_s-latest["time_s"] <= self.config.optical_timeout_s
            valid = bool(latest["observations"]) and fresh
            eye_quality[eye_id] = {"time_s": latest["time_s"], "valid": valid, "fresh": fresh,
                                   "beacon_ids": [o["beacon_id"] for o in latest["observations"]] if valid else []}
            if valid:
                active_observations.extend(latest["observations"])
                measurement_times.append(latest["time_s"])
        prediction = (self.needs_reinitialize or age is None or age > self.config.optical_timeout_s
                      or not active_observations)
        mode = "imu_prediction" if prediction else self._visibility_mode(active_observations)
        # This is the combined *current predicted* geometry for recently valid
        # directions, not the rank of whichever eye happened to arrive last and
        # not full temporal observability. Report time span for asynchronous eyes.
        geometry_H = []
        if not prediction:
            for observation in active_observations:
                try:
                    H = self._predict_bearing(state, observation["eye_id"], observation["beacon_id"])[2]
                    geometry_H.append(H[:, np.r_[0:3, 6:9]])
                except ValueError:
                    continue
        singular = np.linalg.svd(np.vstack(geometry_H), compute_uv=False) if geometry_H else np.zeros(0)
        threshold = max(singular[0]*1e-6, 1e-10) if len(singular) else 1e-10
        rank = int(np.count_nonzero(singular > threshold))
        # Bearing sensitivity to a vertical translation after allowing arbitrary
        # horizontal translation, conditional on the IMU attitude. Units: rad/m.
        vertical_sensitivity = 0.
        if geometry_H:
            position_h = np.vstack(geometry_H)[:, :3]
            xy, z = position_h[:, :2], position_h[:, 2]
            vertical_sensitivity = float(np.linalg.norm(z - xy @ np.linalg.lstsq(xy, z, rcond=1e-6)[0]))
        time_span = max(measurement_times)-min(measurement_times) if measurement_times else None
        accepted_by_pair, rejected_by_pair = {}, {}
        for (eye_id, beacon_id), count in self._accepted_by_eye_beacon.items():
            accepted_by_pair.setdefault(eye_id, {})[beacon_id] = count
        for (eye_id, beacon_id, reason), count in self._rejected_by_eye_beacon.items():
            rejected_by_pair.setdefault(eye_id, {}).setdefault(beacon_id, {})[reason] = count
        std = np.sqrt(np.maximum(0., np.diag(state.P)))
        limits = ["Local EKF requires an explicit initial pose; it does not solve global pose ambiguities.",
                  "Window-center update cannot remove motion distortion inside the optical window.",
                  "No-light prediction drifts; covariance and elapsed time, not smoothness, describe uncertainty.",
                  "Six-axis IMU supplies no independent absolute heading; no automatic zero-velocity constraint."]
        if mode in ("single_eye_single_beacon", "multiple_eyes_same_beacon"):
            limits.append("One known beacon does not independently fix full absolute pose or heading.")
        if mode == "single_eye_single_beacon":
            limits.append("A single instantaneous bearing has no range measurement along its sight line.")
        if self.config.mode == "moving_beacons":
            limits.append("State belongs to the moving LED/IMU body, not to the fixed eye rig.")
        if self.config.attitude_mode == "imu_relative":
            limits.append("Fixture-initialized attitude and gyro bias receive no optical correction; their uncertainty grows with IMU propagation. This is not independent absolute heading.")
        limits.append("Geometry rank linearizes recent valid directions at the current state; asynchronous rays are not simultaneous triangulation or full-history observability.")
        return {"initialized": True, "time_s": state.time_s, "epoch": self.epoch,
                "installation_mode": self.config.mode, "calibration_id": self.config.calibration_id,
                "attitude_mode": self.config.attitude_mode,
                "max_bearing_residual_rad": self.config.max_bearing_residual_rad,
                "p_m": state.p.tolist(), "v_mps": state.v.tolist(), "q_wxyz": state.q.tolist(),
                "bg_rps": state.bg.tolist(), "ba_mps2": state.ba.tolist(),
                "covariance_std": std.tolist(), "position_std_m": std[:3].tolist(),
                "velocity_std_mps": std[3:6].tolist(), "attitude_std_rad": std[6:9].tolist(),
                "mode": mode,
                "last_accepted_observation_mode": state.last_mode,
                "prediction_only": prediction, "needs_reinitialize": self.needs_reinitialize,
                "last_optical_time_s": state.last_optical_time_s, "optical_age_s": age,
                "instantaneous_pose_jacobian_rank": rank,
                "instantaneous_pose_jacobian_singular_values": singular.tolist(),
                "geometry_evaluation_time_s": state.time_s,
                "geometry_measurement_time_span_s": time_span,
                "geometry_time_aligned": time_span is not None and time_span <= 1e-6,
                "geometry_bearing_count": len(geometry_H),
                "vertical_sensitivity_rad_m": vertical_sensitivity,
                "geometry_rank_definition": "current_state_linearization_of_recent_valid_bearings",
                "last_batch_pose_jacobian_rank": state.optical_rank,
                "eye_quality": eye_quality,
                "last_optical_noise": copy.deepcopy(state.optical_noise),
                "accepted_imu_count": self.accepted_imu_count,
                "accepted_bearing_count": self.accepted_bearing_count,
                "accepted_bearing_counts_by_eye_beacon": accepted_by_pair,
                "rejection_counts_by_eye_beacon": rejected_by_pair,
                "accepted_batch_count": self.accepted_batch_count,
                "delayed_replay_count": self.replay_count,
                "history_start_s": self._base.time_s, "history_imu_samples": len(self._imus),
                "retained_optical_batches": len(self._events),
                "rejection_counts": dict(self.rejection_counts), "limitations": limits}
