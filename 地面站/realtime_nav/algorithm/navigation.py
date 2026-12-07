"""Frozen numerical implementation extracted for the 1.1.4 station runtime.
No research imports, recording lookup, training or hardware I/O.
"""
import copy
from bisect import bisect_right
import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation
from . import kernel, angles, rss, gain, health as health_api
from .assets import CAL, read


class StreamFault(ValueError):
    pass

class ImuBuffer:
    def __init__(self, bias, mount, strict):
        self.bias = np.asarray(bias, float)
        self.mount = mount
        self.strict = strict
        self.ts, self.accs, self.rotations = [], [], []
        self.last_packet = None
        self.duplicate_count = 0
        self.maximum_count = 0

    def push(self, t, v, flags):
        t = float(t)
        v = np.asarray(v, float)
        if v.shape != (16,) or not np.isfinite(v).all() or (int(flags) & 3) != 1:
            return False
        if abs(np.linalg.norm(v[12:16]) - 1) >= .05:
            return False
        if not np.isfinite(t):
            raise StreamFault("nonfinite_imu_time")
        if self.ts and t <= self.ts[-1]:
            if t == self.ts[-1] and np.array_equal(v, self.last_packet):
                self.duplicate_count += 1
                return False
            raise StreamFault("imu_time_regression_or_changed_duplicate")
        q = Rotation.from_quat(v[[13, 14, 15, 12]])
        self.ts.append(t)
        self.accs.append(q.apply(v[:3] - self.bias)[:2])
        self.rotations.append((q * self.mount).as_matrix())
        self.last_packet = v.copy()
        if len(self.ts) > 2:
            cut = max(0, bisect_right(self.ts, t - 2.) - 1)
            if cut:
                del self.ts[:cut]
                del self.accs[:cut]
                del self.rotations[:cut]
        self.maximum_count = max(self.maximum_count, len(self.ts))
        return True

    def R(self, t):
        k = bisect_right(self.ts, t) - 1
        if k < 0:
            raise StreamFault("imu_not_available_at_target")
        if self.strict and t - self.ts[k] > .02 + 1e-9:
            raise StreamFault("imu_sample_gap_over_20ms")
        return self.rotations[k]

    def latest(self, t):
        k = bisect_right(self.ts, t) - 1
        return None if k < 0 else self.ts[k]

    def integral(self, start, end):
        if end <= start:
            return np.zeros(2), np.zeros(2), start
        ts = np.asarray(self.ts)
        inside = ts[(ts > start) & (ts < end)]
        knots = np.r_[start, inside, end]
        left, dt = knots[:-1], np.diff(knots)
        index = ts.searchsorted(left, side="right") - 1
        if np.any(index < 0):
            raise StreamFault("imu_history_does_not_cover_state")
        # Check the actual right-end age of every held sample, not only the
        # latest timestamp. Fresh packets after a hole cannot hide that hole.
        if self.strict and np.any(knots[1:] - ts[index] > .02 + 1e-9):
            raise StreamFault("imu_integration_gap_over_20ms")
        aa = np.asarray(self.accs)[index]
        dv = np.sum(aa * dt[:, None], axis=0)
        dp = np.sum(aa * (dt * (end - left - .5 * dt))[:, None], axis=0)
        return dp, dv, float(ts[index].max())

class PressureBuffer:
    def __init__(self, surface_pa, density, datum_pa):
        self.surface, self.density, self.datum = float(surface_pa), float(density), float(datum_pa)
        if not all(np.isfinite([self.surface, self.density, self.datum])) or self.density <= 0:
            raise ValueError("invalid pressure conversion")
        self.raw = []
        self.finalized = []
        self.duplicate_count = 0

    def push(self, t, seq, p, temp, d1, d2, reserved):
        row = dict(t=float(t), seq=int(seq), p=float(p), temp=float(temp),
                   d1=int(d1), d2=int(d2), reserved=int(reserved))
        if not all(np.isfinite([row["t"], row["p"], row["temp"]])):
            raise StreamFault("nonfinite_pressure_packet")
        if self.raw and row["t"] <= self.raw[-1]["t"]:
            if all(value == self.raw[-1][key] for key, value in row.items()):
                self.duplicate_count += 1
                return False
            raise StreamFault("pressure_time_regression_or_changed_duplicate")
        row["z"] = (row["p"] - self.surface) / (self.density * 9.80665)
        row["good"] = reserved == 0 and 0 < d1 <= 0xffffff and 0 < d2 <= 0xffffff
        if self.raw:
            previous = self.raw[-1]
            rejected = False
            if len(self.raw) >= 2:
                triple = [self.raw[-2], previous, row]
                dt = np.diff([v["t"] for v in triple])
                seqs = np.diff([v["seq"] for v in triple])
                if all(v["good"] for v in triple) and np.all(seqs == 1) and np.all((dt > 0) & (dt <= .085)):
                    def spike(vals, between, away):
                        l, mid, r = vals
                        return abs(l-r) <= between and min(abs(mid-l), abs(mid-r)) >= away and (mid-l)*(mid-r) > 0
                    rejected = spike([v["z"] for v in triple], .05, .20) or spike([v["temp"]/100 for v in triple], .1, 1.)
            self.finalized.append(dict(t=previous["t"], confirm=row["t"], valid=previous["good"] and not rejected,
                                       cm=100*(previous["z"] + (self.surface-self.datum)/(self.density*9.80665))))
        self.raw.append(row)
        self.raw = self.raw[-2:]
        self.finalized = [r for r in self.finalized if r["t"] >= row["t"] - 2.]
        return True

    def at(self, t):
        candidates = [r for r in self.finalized if r["valid"] and r["t"] <= t and
                      t-r["t"] <= .16 and r["confirm"] <= t+1e-9]
        return (candidates[-1]["cm"], candidates[-1]["t"]) if candidates else (np.nan, None)

class CausalNavigator:
    def __init__(self, model, *, boot_id, surface_pa, density_kg_m3, correlation=0., strict=True):
        if correlation not in (0., .5):
            raise ValueError("only the predeclared baseline or candidate is implemented")
        self.model = copy.deepcopy(model)
        self.boot_id = str(boot_id)
        self.strict = bool(strict)
        self.correlation = correlation
        self.kernel = kernel
        self.imu = ImuBuffer(CAL['bias'], Rotation.from_euler('xyz',CAL['mount_euler_xyz_deg'],degrees=True), strict)
        self.pressure = PressureBuffer(surface_pa, density_kg_m3, model["optical"]["pressure_datum_pa"])
        self.rss_model = read('rss_model.json')
        self.bank = gain.GainBank(read('gain_contract.json')["gain_bank"])
        prior = model["optical"]["boot_axes"].get(self.boot_id)
        self.axis = None if prior is None else np.deg2rad(prior["axis_deg"])
        self.heading_source = "unknown_boot" if prior is None else "frozen_calibration_boot"
        self.health = health_api.HealthMonitor("unknown" if prior is None else "known")
        self.state = self.P = self.center = None
        self.output_state = self.output_cov = None
        self.output_s = self.last_release = self.last_arrival = None
        self.fault = None
        self.anchor_records = []
        self.gain_records = []
        self.last_raw = None
        self.prepared = None

    def _identity(self, boot_id):
        if str(boot_id) != self.boot_id:
            self.fault = "boot_changed_new_navigator_required"
            raise StreamFault(self.fault)

    def push_imu(self, *, boot_id, time_s, values, flags):
        self._identity(boot_id)
        try:
            return self.imu.push(time_s, values, flags)
        except StreamFault as exc:
            self.fault = str(exc)
            raise

    def push_pressure(self, *, boot_id, time_s, seq, p, temp, d1, d2, reserved):
        self._identity(boot_id)
        try:
            return self.pressure.push(time_s, seq, p, temp, d1, d2, reserved)
        except StreamFault as exc:
            self.fault = str(exc)
            raise

    def prepare(self, frame):
        k = self.kernel
        frame = frame.copy(deep=True).reset_index(drop=True)
        if len(frame) != 6 or set(zip(frame.eye, frame.lamp)) != {(e, l) for e in (0, 1) for l in (1, 2, 3)}:
            raise StreamFault("incomplete_or_duplicate_feature_block")
        centers, available = frame.t_s.unique(), frame.available_s.unique()
        if len(centers) != 1 or len(available) != 1:
            raise StreamFault("mixed_feature_epochs")
        center, release = float(centers[0]), float(available[0])
        if not np.isfinite([center, release]).all() or abs(release-center-.25) > 1e-9:
            raise StreamFault("wrong_feature_availability")
        if not frame.window_s.eq(.5).all() or (frame.raw_max_t_s.dropna() > release+1e-9).any():
            raise StreamFault("future_or_wrong_window_feature")
        R = self.imu.R(center)
        depth, pressure_s = self.pressure.at(center)
        optical = self.model["optical"]
        f = angles.extended(frame.copy(), optical["today_elevation_support"])
        f = angles.apply_coupling(f, optical)
        f["N_deg"] = angles.corrected(f, optical)
        f = f.sort_values(["t_s", "lamp", "eye"]).reset_index(drop=True)
        eye_depth = depth - (R @ (kernel.EYE-kernel.PORT))[2]
        keep = angles.admitted(f, self.model["config"]) & np.isfinite(eye_depth)
        f = f[keep].reset_index(drop=True)
        weight = np.sqrt(np.clip(f.snr.to_numpy()/10, .25, 1.))
        ep = np.asarray(optical["elevation_correction"])[f.eye.to_numpy(int)]
        elevation = f.B_el.to_numpy()*(1+ep[:, 1])+ep[:, 0]
        ei = np.flatnonzero(np.isfinite(elevation) & f.B_shape_weight.gt(0).to_numpy()) if self.model["config"].get("elevation", False) else np.array([], int)
        angle = np.deg2rad(f.N_deg.to_numpy()+np.array(CAL['eye_mount_deg'])[f.eye])
        lever = np.array(CAL['eye_lever_m'])[f.eye]
        lamp = np.c_[(3-f.lamp.to_numpy())*1.5, np.zeros(len(f)), np.full(len(f), eye_depth/100+optical["landmarks_m"][0][2])]
        el = np.deg2rad(elevation[ei])
        unit = np.c_[np.cos(el)*np.cos(angle[ei]), np.cos(el)*np.sin(angle[ei]), np.sin(el)]
        dz = (unit @ R.T)[:, 2]
        height = lamp[ei, 2] - (np.c_[np.zeros(len(ei)), lever[ei], np.zeros(len(ei))] @ R.T)[:, 2]
        admitted_el = ~((abs(height) > .02) & (abs(dz) > np.sin(np.deg2rad(2))) & (height*dz < 0))
        ei, el = ei[admitted_el], el[admitted_el]
        w = dict(angle=angle, lever=np.asarray(lever), lamp=lamp, weight=weight, ei=ei,
                 elevation=el, ew=weight[ei]*np.sqrt(f.B_shape_weight.to_numpy()[ei]), lamps=f.lamp.to_numpy(int),
                 R=R, _center=center)
        source = frame.set_index(["eye", "lamp"], verify_integrity=True)
        raw = source.loc[pd.MultiIndex.from_frame(f[["eye", "lamp"]])].reset_index()
        w["_rss"] = rss.sensor_measurements(raw, self.rss_model)
        w["_group_id"] = raw.eye.to_numpy(int)*3+raw.lamp.to_numpy(int)-1
        self.prepared = dict(frame=f, window=w, depth_cm=depth, pressure_s=pressure_s, release_s=release, center_s=center)
        return self.prepared

    def _anchor(self, w, xy, meta):
        t, k = w["_center"], self.kernel
        self.bank.prune(t)
        good = xy is not None and len(set(w["lamps"])) >= 2 and meta.get("optimizer_success", False) and not meta.get("at_bound", True) and meta.get("condition", np.inf) <= 10 and meta.get("normalized_residual_rms", np.inf) <= 1
        if not good:
            return
        distance = np.linalg.norm(k.ray(np.r_[xy, 0., 0., self.axis], w, eye_state=True), axis=1)
        bounds = np.asarray(self.rss_model["range_bounds_m"])[w["_group_id"]]
        m = w["_rss"]
        good = m["quality"] & m["shape_domain"] & (distance >= bounds[:, 0]) & (distance <= bounds[:, 1])
        h = -2*np.log(distance)-self.rss_model["k_per_m"]*(distance-1)
        residual = m["z"]-h
        for lamp in sorted(set(w["lamps"][good])):
            take = good & (w["lamps"] == lamp)
            value = float(np.mean(residual[take]))
            status = self.bank.add(int(lamp), t, value)
            self.anchor_records.append(dict(center_s=t, lamp=int(lamp), gain_log=value, status=status))
        self.anchor_records = self.anchor_records[-64:]

    def angle_update(self, x, P, w):
        if not len(w["angle"]):
            return x, P, 0
        k = self.kernel
        original = x.copy()
        z, std = k.measured(w), k.sigmas(w)
        R0 = np.diag(std**2)
        if self.correlation:
            na = len(w["angle"])
            for lamp in set(w["lamps"]):
                ids = np.flatnonzero(w["lamps"] == lamp)
                for i in ids:
                    for j in ids:
                        if i != j:
                            R0[i, j] = self.correlation*std[i]*std[j]
        for _ in range(k.CFG["update_iterations"]):
            pred = k.predicted(x, w)
            e = k.residual(z, pred, w)
            H = np.zeros((len(e), 5))
            for j in (0, 1, 4):
                step = 1e-5 if j < 2 else 1e-6
                y = x.copy()
                y[j] += step
                H[:, j] = -k.residual(pred, k.predicted(y, w), w)/step
            uncertainty = np.sqrt(np.maximum(np.diag(H@P@H.T), 0))
            scale = np.maximum(std, np.minimum(uncertainty, 3*std))
            weight = 1/np.sqrt(1+(e/(2*scale))**2)
            if self.correlation:
                D = 1/np.maximum(weight, .02)
                R = R0*D[:, None]*D[None, :]
            else:
                R = np.diag((std/np.maximum(weight, .02))**2)
            K = np.linalg.solve(H@P@H.T+R, H@P).T
            x = original+K@(e+H@(x-original))
        I = np.eye(5)-K@H
        post = I@P@I.T+K@R@K.T
        P = (post+post.T)/2
        Hv = np.zeros((2, 5))
        Hv[0, 2] = Hv[1, 3] = 1
        Rv = np.eye(2)*.5**2
        Kv = np.linalg.solve(Hv@P@Hv.T+Rv, Hv@P).T
        x = x-Kv@x[2:4]
        J = np.eye(5)-Kv@Hv
        P = J@P@J.T+Kv@Rv@Kv.T
        return x, (P+P.T)/2, int(np.count_nonzero(weight < .25))

    def step_features(self, frame, *, boot_id, now_s):
        self._identity(boot_id)
        now = float(now_s)
        try:
            if self.fault:
                raise StreamFault(self.fault)
            if not np.isfinite(now) or (self.last_arrival is not None and now < self.last_arrival):
                raise StreamFault("arrival_clock_regression")
            prepared = self.prepare(frame)
            center, release, w = prepared["center_s"], prepared["release_s"], prepared["window"]
            if now < release-1e-9:
                raise StreamFault("future_feature_release")
            if self.last_release is not None and release <= self.last_release:
                raise StreamFault("duplicate_or_regressing_feature_release")
            if self.strict and now-release > .5+1e-9:
                raise StreamFault("feature_transport_stale")
            if self.strict and self.center is not None and center-self.center > .5+1e-9:
                raise StreamFault("optical_stream_gap_reinitialize")
            self.last_arrival, self.last_release = now, release
            raw, meta = (None, dict(reason="heading_uninitialized")) if self.axis is None else self.kernel.raw_fix(w, self.axis)
            self.last_raw = dict(center_s=center, available_s=release, axis_deg=None if self.axis is None else float(np.degrees(self.axis)),
                                 n_lamps=len(set(w["lamps"])), reason=meta["reason"],
                                 geometry_condition=meta.get("condition", np.nan),
                                 eye_x_row_m=np.nan if raw is None else raw[0], eye_y_row_m=np.nan if raw is None else raw[1])
            if self.axis is not None:
                self._anchor(w, raw, meta)
            initialized, used = False, 0
            if self.state is None and raw is not None:
                lever = (self.kernel.orientation(self.axis, w["R"])@(kernel.EYE/100))[:2]
                self.state = np.r_[raw-lever, np.zeros(2), self.axis]
                yaw_sigma = 2. if self.heading_source == "frozen_calibration_boot" else 8.
                self.P = np.diag([.25**2]*2+[.5**2]*2+[np.deg2rad(yaw_sigma)**2])
                self.center = center
                initialized = True
            if self.state is not None:
                down = 0
                if not initialized:
                    self.state, self.P, _ = self.kernel.propagate(self.state, self.P, self.center, center, self.imu)
                    self.state, self.P, down = self.angle_update(self.state, self.P, w)
                    queries = {lamp: self.bank.query(lamp, center) for lamp in (1, 2, 3)}
                    if len(set(w["lamps"])) == 1:
                        lamp = int(w["lamps"][0])
                        assert not queries[lamp]["ready"] or queries[lamp]["latest_center_s"] < center-1e-10
                        w["_rss"] = gain.corrected_measurements(w["_rss"], queries[lamp], w["_group_id"], self.rss_model)
                        self.state, self.P, info = rss.update(self.state, self.P, w, self.kernel.ray, self.rss_model["k_per_m"])
                        used = info["used"]
                    self.gain_records.append(dict(center_s=center, used=used, **{f"gain{l}_ready": v["ready"] for l, v in queries.items()}))
                    self.gain_records = self.gain_records[-64:]
                self.center = center
                self.output_state, self.output_cov, maximum_input = self.kernel.propagate(self.state, self.P, center, release, self.imu)
                assert maximum_input <= release+1e-9
                self.output_s = release
                nav = dict(target_s=release, available_s=release, center_s=center,
                           status="forward_updated" if len(w["angle"]) else "inertial_only",
                           **{f"x{i}": float(v) for i, v in enumerate(self.output_state)},
                           position_sigma_m=float(np.sqrt(np.linalg.eigvalsh(self.output_cov[:2, :2]).max())),
                           n_lamps=len(set(w["lamps"])), maximum_input_s=release, strongly_downweighted=down,
                           imu_sample_s=self.imu.latest(release), pressure_sample_at_center_s=prepared["pressure_s"],
                           heading_available_s=0. if self.heading_source == "frozen_calibration_boot" else None)
            else:
                nav = dict(target_s=release, available_s=release, center_s=center, status="uninitialized",
                           **{f"x{i}": np.nan for i in range(5)}, position_sigma_m=np.nan,
                           n_lamps=len(set(w["lamps"])), maximum_input_s=release)
            support = len(set(w["lamps"])) >= 2 or (len(set(w["lamps"])) == 1 and used > 0)
            status = self.health.step(now, state=self.output_state, state_s=self.output_s,
                                      initialized=self.state is not None,
                                      optical_s=release if self.state is not None and len(w["angle"]) else None,
                                      optical_horizontal_support=support,
                                      imu_s=self.imu.latest(now), pressure_s=self.pressure.at(now)[1])
            return dict(navigation=nav, health=status, rss_used=used, raw=self.last_raw)
        except StreamFault as exc:
            self.fault = str(exc)
            return dict(navigation=None, health=dict(status="INVALID", reasons=self.fault, motion_test_ready=False), raw=self.last_raw)

    def estimate(self, now_s):
        now = float(now_s)
        state = None
        cm, pressure_s = self.pressure.at(now)
        health = self.health.step(now, initialized=self.state is not None, imu_s=self.imu.latest(now), pressure_s=pressure_s)
        if self.fault:
            health.update(status="INVALID", reasons=self.fault, motion_test_ready=False)
        if self.output_state is not None and health["status"] != "INVALID" and now >= self.output_s:
            try:
                state, _, used = self.kernel.propagate(self.output_state, self.output_cov, self.output_s, now, self.imu)
                xy = self.kernel.row_top(state[:2], state[4], self.imu.R(now), self.model)
                xyz = [float(xy[0]), float(xy[1]), float(self.model["pool_floor"]["z_offset_cm"]-cm) if np.isfinite(cm) else None]
            except StreamFault as exc:
                self.fault = str(exc)
                health.update(status="INVALID", reasons=self.fault)
                xyz = None
        else:
            xyz = None
        return dict(time_s=now, position_cm=xyz, state=None if state is None else state.tolist(),
                    health=health, boot_id=self.boot_id, heading_source=self.heading_source)
