"""Deterministic synthetic regression tests. None are bench accuracy claims."""
import copy
import math
import unittest

import numpy as np

from inertial_fusion import (FusionConfig, InertialFusion, quaternion_exp,
                             quaternion_multiply, rotation_matrix)


def config_dict(mode="moving_eyes", **overrides):
    result = {
        "mode": mode, "calibration_id": "SYNTHETIC_TEST_ONLY",
        "gravity_world_mps2": [0., 0., -9.80665],
        "eyes": {
            "left": {"calibrated": True}, "right": {"calibrated": True}},
        "beacons": {}, "max_imu_gap_s": .02,
        "noise": {"accel_noise_density": .015, "gyro_noise_density": .001,
                  "accel_bias_rw": .0005, "gyro_bias_rw": .00005},
    }
    for name, x in (("left", -.15), ("right", .15)):
        if mode == "moving_eyes":
            result["eyes"][name].update(p_body_m=[x, 0., 0.], q_body_eye_wxyz=[1., 0., 0., 0.])
        else:
            result["eyes"][name].update(p_world_m=[x, 0., 0.], q_world_eye_wxyz=[1., 0., 0., 0.])
    points = ((-.8, .4, 3.), (.8, -.4, 3.5), (.4, .8, 4.)) if mode == "moving_eyes" else (
        (-.15, 0., 0.), (.15, 0., 0.), (0., .15, .08))
    key = "position_world_m" if mode == "moving_eyes" else "position_body_m"
    result["beacons"] = {str(i+1): {key: list(p)} for i, p in enumerate(points)}
    result.update(overrides)
    return result


def make_filter(mode="moving_eyes", p=None, v=None, std=None, **overrides):
    result = InertialFusion(FusionConfig.from_dict(config_dict(mode, **overrides)))
    result.initialize(time_s=0., p_m=p if p is not None else [0., 0., 0. if mode == "moving_eyes" else 2.],
                      v_mps=v if v is not None else [0., 0., 0.], q_wxyz=[1., 0., 0., 0.],
                      bg_rps=[0., 0., 0.], ba_mps2=[0., 0., 0.],
                      covariance_std=std if std is not None else [.1]*3+[.1]*3+[.03]*3+[.01]*3+[.05]*3,
                      epoch="test")
    return result


def imu(t, sequence, accel=(0., 0., 9.80665), gyro=(0., 0., 0.)):
    return {"time_s": t, "sequence": sequence, "epoch": "test",
            "accel_mps2": list(accel), "gyro_rps": list(gyro)}


def observation(config, eye_id, beacon_id, p, yaw=0., sigma=.003):
    # Independent analytic planar ground truth, not estimator prediction code.
    c, s = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
    eye = config["eyes"][eye_id]
    if config["mode"] == "moving_eyes":
        ray = R.T@(np.asarray(config["beacons"][beacon_id]["position_world_m"])-p)-eye["p_body_m"]
    else:
        ray = np.asarray(p)+R@np.asarray(config["beacons"][beacon_id]["position_body_m"])-eye["p_world_m"]
    ray /= np.linalg.norm(ray)
    return {"eye_id": eye_id, "beacon_id": beacon_id, "direction_eye": ray.tolist(),
            "sigma_rad": sigma, "valid": True, "calibrated": True,
            "saturated": False, "gain_generation": 0}


def batch(t, observations, width=0., **kwargs):
    return {"time_s": t, "window_start_s": t-width/2., "window_end_s": t+width/2.,
            "epoch": "test", "observations": observations, **kwargs}


class FusionTests(unittest.TestCase):
    def advance(self, fusion, end, accel=(0., 0., 9.80665), gyro=(0., 0., 0.)):
        start = fusion.last_sequence or 0
        for i in range(start+1, int(round(end*100))+1):
            self.assertTrue(fusion.push_imu(imu(i/100., i, accel, gyro))["accepted"])

    def test_explicit_calibration_and_initial_conditions(self):
        bad = config_dict()
        bad["eyes"]["left"]["calibrated"] = False
        with self.assertRaises(ValueError):
            FusionConfig.from_dict(bad)
        bad = config_dict()
        del bad["gravity_world_mps2"]
        with self.assertRaises(ValueError):
            FusionConfig.from_dict(bad)
        fusion = InertialFusion(FusionConfig.from_dict(config_dict()))
        self.assertFalse(fusion.push_imu(imu(.01, 1))["accepted"])

    def test_gravity_stationary_and_known_acceleration(self):
        fusion = make_filter()
        self.advance(fusion, 1.)
        np.testing.assert_allclose(fusion.state.p, np.zeros(3), atol=1e-12)
        self.advance(fusion, 2., accel=(.2, -.1, 9.80665))
        np.testing.assert_allclose(fusion.state.p, [.1, -.05, 0.], atol=1e-10)
        np.testing.assert_allclose(fusion.state.v, [.2, -.1, 0.], atol=1e-10)

    def test_pure_yaw_rotation_no_fake_translation(self):
        fusion = make_filter()
        self.advance(fusion, 2., gyro=(0., 0., .5))
        np.testing.assert_allclose(fusion.state.p, [0., 0., 0.], atol=1e-10)
        np.testing.assert_allclose(fusion.state.q, [math.cos(.5), 0., 0., math.sin(.5)], atol=1e-10)

    def test_roll_rotation_gravity_compensation(self):
        fusion = make_filter()
        rate = .6
        for i in range(1, 201):
            roll_mid = rate*(i-.5)/100.
            accel = (0., 9.80665*math.sin(roll_mid), 9.80665*math.cos(roll_mid))
            fusion.push_imu(imu(i/100., i, accel, (rate, 0., 0.)))
        np.testing.assert_allclose(fusion.state.p, 0., atol=1e-10)
        np.testing.assert_allclose(fusion.state.q, [math.cos(.6), math.sin(.6), 0., 0.], atol=1e-10)

    def test_analytic_jacobians_for_both_installations(self):
        for mode in ("moving_eyes", "moving_beacons"):
            fusion = make_filter(mode)
            fusion.state.q = quaternion_exp(np.array([.15, -.08, .2]))
            direction, basis, H = fusion._predict_bearing(fusion.state, "right", "2")
            for column in list(range(3))+list(range(6, 9)):
                changed = fusion.state.clone()
                eps = 1e-6
                if column < 3:
                    changed.p[column] += eps
                else:
                    dtheta = np.zeros(3)
                    dtheta[column-6] = eps
                    changed.q = quaternion_multiply(changed.q, quaternion_exp(dtheta))
                actual = fusion._predict_bearing(changed, "right", "2")[0]
                np.testing.assert_allclose(basis.T@(actual-direction)/eps, H[:, column], atol=2e-6)

    def test_all_visibility_modes_and_prediction(self):
        fusion = make_filter()
        cfg = config_dict()
        modes = [([("left", "1")], "single_eye_single_beacon"),
                 ([("left", "1"), ("left", "2")], "single_eye_multiple_beacons"),
                 ([("left", "1"), ("right", "1")], "multiple_eyes_same_beacon"),
                 ([("left", "1"), ("right", "2")], "multiple_eyes_different_beacons"),
                 ([("left", "1"), ("left", "2"), ("right", "1"), ("right", "2")],
                  "multiple_eyes_multiple_beacons")]
        for i, (pairs, mode) in enumerate(modes, 1):
            self.advance(fusion, i*.1)
            result = fusion.push_bearings(batch(i*.1, [observation(cfg, e, b, np.zeros(3)) for e, b in pairs]))
            self.assertTrue(result["accepted"])
            self.assertEqual(result["mode"], mode)
        before = np.trace(fusion.state.P)
        self.advance(fusion, 2.5)
        self.assertTrue(fusion.snapshot()["prediction_only"])
        self.assertGreater(np.trace(fusion.state.P), before)
        self.assertTrue(fusion.push_bearings(batch(2.5, [observation(cfg, "left", "1", np.zeros(3))]))["accepted"])

    def test_single_ray_does_not_create_range_measurement(self):
        cfg = config_dict()
        cfg["eyes"]["left"]["p_body_m"] = [0., 0., 0.]
        cfg["beacons"] = {"1": {"position_world_m": [0., 0., 3.]}}
        fusion = InertialFusion(FusionConfig.from_dict(cfg))
        fusion.initialize(time_s=0., p_m=[0., 0., .5], v_mps=[0., 0., 0.], q_wxyz=[1., 0., 0., 0.],
                          bg_rps=[0., 0., 0.], ba_mps2=[0., 0., 0.], covariance_std=[.2]*15, epoch="test")
        original_range_variance = fusion.state.P[2, 2]
        fusion.push_bearings(batch(0., [observation(cfg, "left", "1", np.zeros(3))]))
        self.assertAlmostEqual(fusion.state.p[2], .5)
        self.assertAlmostEqual(fusion.state.P[2, 2], original_range_variance)
        self.assertEqual(fusion.snapshot()["instantaneous_pose_jacobian_rank"], 2)

    def test_delayed_insertion_keeps_later_accepted_measurements(self):
        chronological, delayed = make_filter(), make_filter()
        cfg = config_dict()
        events = [batch(t, [observation(cfg, e, b, np.array([.008*t, -.004*t, 0.]))
                            for e, b in (("left", "1"), ("right", "2"))]) for t in (.3, .6, .9)]
        for i in range(1, 121):
            sample = imu(i/100., i, (.01, -.005, 9.80665))
            chronological.push_imu(sample)
            delayed.push_imu(sample)
            for event in events:
                if abs(i/100.-event["time_s"]) < 1e-8:
                    self.assertTrue(chronological.push_bearings(copy.deepcopy(event))["accepted"])
        for index in (2, 0, 1):
            self.assertTrue(delayed.push_bearings(copy.deepcopy(events[index]))["accepted"])
        self.assertEqual(delayed.accepted_batch_count, 3)
        self.assertEqual(delayed.snapshot()["retained_optical_batches"], 3)
        np.testing.assert_allclose(delayed.state.p, chronological.state.p, atol=1e-12)
        np.testing.assert_allclose(delayed.state.q, chronological.state.q, atol=1e-12)
        np.testing.assert_allclose(delayed.state.P, chronological.state.P, atol=1e-12)

    def test_history_pruning_still_replays_delayed_observation(self):
        fusion = make_filter(history_s=.4)
        self.advance(fusion, 1.)
        valid = observation(config_dict(), "left", "1", np.zeros(3))
        self.assertTrue(fusion.push_bearings(batch(.8, [valid]))["accepted"])
        self.assertEqual(fusion.push_bearings(batch(.1, [valid]))["reason"], "bearing_too_old")
        self.assertLessEqual(len(fusion._imus), 42)

    def test_overlap_rejected_per_eye_but_other_eye_accepted(self):
        fusion = make_filter()
        self.advance(fusion, 1.)
        cfg = config_dict()
        self.assertTrue(fusion.push_bearings(batch(.5, [observation(cfg, "left", "1", np.zeros(3))], .4))["accepted"])
        self.assertEqual(fusion.push_bearings(batch(.6, [observation(cfg, "left", "2", np.zeros(3))], .4))["reason"],
                         "overlapping_window")
        self.assertTrue(fusion.push_bearings(batch(.5, [observation(cfg, "right", "1", np.zeros(3))], .4))["accepted"])
        self.assertEqual(fusion.snapshot()["mode"], "multiple_eyes_same_beacon")
        fusion.push_bearings(batch(.8, [], eye_id="left"))
        self.assertEqual(fusion.snapshot()["mode"], "single_eye_single_beacon")

    def test_split_eye_batches_report_same_joint_geometry_as_combined(self):
        split, combined = make_filter(), make_filter()
        cfg = config_dict()
        observations = [observation(cfg, eye, "1", np.zeros(3)) for eye in ("left", "right")]
        for fusion in (split, combined):
            self.advance(fusion, 1.)
        for item in observations:
            self.assertTrue(split.push_bearings(batch(.5, [item], .4))["accepted"])
        self.assertTrue(combined.push_bearings(batch(.5, observations, .4))["accepted"])
        a, b = split.snapshot(), combined.snapshot()
        self.assertEqual(a["mode"], "multiple_eyes_same_beacon")
        self.assertEqual(a["instantaneous_pose_jacobian_rank"], 3)
        self.assertEqual(a["instantaneous_pose_jacobian_rank"], b["instantaneous_pose_jacobian_rank"])
        np.testing.assert_allclose(a["instantaneous_pose_jacobian_singular_values"],
                                   b["instantaneous_pose_jacobian_singular_values"], atol=1e-12)
        self.assertEqual(a["geometry_bearing_count"], 2)
        self.assertTrue(a["geometry_time_aligned"])

    def test_partial_overlap_preserves_independent_other_eye_and_counts(self):
        fusion = make_filter()
        self.advance(fusion, 1.)
        cfg = config_dict()
        left = observation(cfg, "left", "1", np.zeros(3))
        right = observation(cfg, "right", "1", np.zeros(3))
        fusion.push_bearings(batch(.5, [left], .4))
        result = fusion.push_bearings(batch(.6, [left, right], .4))
        self.assertTrue(result["accepted"])
        self.assertEqual(result["accepted_observations"], 1)
        self.assertEqual(result["overlapping_eyes"], ["left"])
        snap = fusion.snapshot()
        self.assertEqual(snap["accepted_bearing_count"], 2)
        self.assertEqual(snap["accepted_bearing_counts_by_eye_beacon"], {"left": {"1": 1}, "right": {"1": 1}})
        self.assertEqual(snap["rejection_counts_by_eye_beacon"]["left"]["1"]["overlapping_window"], 1)
        self.assertEqual(snap["instantaneous_pose_jacobian_rank"], 3)
        self.assertAlmostEqual(snap["geometry_measurement_time_span_s"], .1)
        self.assertFalse(snap["geometry_time_aligned"])

    def test_partial_saturation_removes_old_eye_and_late_valid_cannot_revive(self):
        fusion = make_filter()
        self.advance(fusion, 1.)
        cfg = config_dict()
        left = observation(cfg, "left", "1", np.zeros(3))
        right = observation(cfg, "right", "1", np.zeros(3))
        fusion.push_bearings(batch(.2, [left, right]))
        bad_left = {**left, "saturated": True, "valid": False}
        result = fusion.push_bearings(batch(.4, [bad_left, right]))
        self.assertTrue(result["accepted"])
        self.assertEqual(result["accepted_observations"], 1)
        snap = fusion.snapshot()
        self.assertEqual(snap["mode"], "single_eye_single_beacon")
        self.assertEqual(snap["instantaneous_pose_jacobian_rank"], 2)
        self.assertFalse(snap["eye_quality"]["left"]["valid"])
        self.assertEqual(snap["rejection_counts_by_eye_beacon"]["left"]["1"]["saturated_or_unspecified"], 1)
        # A delayed historical update still helps the state, but does not mean
        # the left eye's more recent saturation has ended.
        self.assertTrue(fusion.push_bearings(batch(.3, [left]))["accepted"])
        snap = fusion.snapshot()
        self.assertEqual(snap["mode"], "single_eye_single_beacon")
        self.assertEqual(snap["eye_quality"]["left"]["time_s"], .4)
        self.assertFalse(snap["eye_quality"]["left"]["valid"])
        self.assertEqual(snap["accepted_bearing_count"], 4)

    def test_partial_outlier_revokes_eye_and_single_eye_id_cache_is_replaced(self):
        fusion = make_filter()
        self.advance(fusion, 1.)
        cfg = config_dict()
        left = observation(cfg, "left", "1", np.zeros(3))
        right = observation(cfg, "right", "1", np.zeros(3))
        fusion.push_bearings(batch(.2, [left, right]))
        outlier = {**left, "direction_eye": [0., 1., 0.]}
        result = fusion.push_bearings(batch(.4, [outlier, right]))
        self.assertTrue(result["accepted"])
        self.assertEqual(fusion.snapshot()["mode"], "single_eye_single_beacon")
        self.assertFalse(fusion.snapshot()["eye_quality"]["left"]["valid"])
        left2 = observation(cfg, "left", "2", np.zeros(3))
        fusion.push_bearings(batch(.6, [left, left2]))
        fusion.push_bearings(batch(.8, [{**left, "valid": False}, left2]))
        self.assertEqual(fusion.snapshot()["eye_quality"]["left"]["beacon_ids"], ["2"])

    def test_global_loss_clears_visible_geometry_but_preserves_history(self):
        fusion = make_filter()
        self.advance(fusion, 1.)
        cfg = config_dict()
        items = [observation(cfg, eye, "1", np.zeros(3)) for eye in ("left", "right")]
        fusion.push_bearings(batch(.5, items))
        covariance = fusion.state.P.copy()
        fusion.push_bearings(batch(.8, []))
        snap = fusion.snapshot()
        self.assertTrue(snap["prediction_only"])
        self.assertEqual(snap["instantaneous_pose_jacobian_rank"], 0)
        self.assertEqual(snap["geometry_bearing_count"], 0)
        self.assertEqual(snap["accepted_bearing_count"], 2)
        self.assertEqual(snap["retained_optical_batches"], 1)
        np.testing.assert_array_equal(fusion.state.P, covariance)

    def test_bad_measurements_do_not_change_state(self):
        cases = [("saturated", True, "saturated_or_unspecified"),
                 ("calibrated", False, "uncalibrated"),
                 ("gain_generation", None, "gain_mixed_or_unknown"),
                 ("gain_mixed", True, "gain_mixed_or_unknown"),
                 ("beacon_id", "unknown", "unknown_beacon"),
                 ("sigma_rad", 0., "invalid_direction_or_sigma")]
        for key, value, reason in cases:
            fusion = make_filter()
            self.advance(fusion, .1)
            item = observation(config_dict(), "left", "1", np.zeros(3))
            item[key] = value
            before = fusion.state.clone()
            self.assertFalse(fusion.push_bearings(batch(.1, [item]))["accepted"])
            self.assertEqual(fusion.rejection_counts[reason], 1)
            np.testing.assert_array_equal(fusion.state.P, before.P)
            np.testing.assert_array_equal(fusion.state.p, before.p)

    def test_outlier_and_antipodal_gating(self):
        fusion = make_filter()
        self.advance(fusion, .1)
        item = observation(config_dict(), "left", "1", np.zeros(3))
        item["direction_eye"] = [0., 1., 0.]
        self.assertFalse(fusion.push_bearings(batch(.1, [item]))["accepted"])
        self.assertEqual(fusion.rejection_counts["innovation_gate"], 1)
        item = observation(config_dict(), "left", "1", np.zeros(3))
        item["direction_eye"] = (-np.asarray(item["direction_eye"])).tolist()
        self.assertFalse(fusion.push_bearings(batch(.1, [item]))["accepted"])
        self.assertEqual(fusion.rejection_counts["antipodal_direction"], 1)

    def test_time_sequence_epoch_contract(self):
        fusion = make_filter()
        self.assertTrue(fusion.push_imu(imu(.01, 10))["accepted"])
        self.assertEqual(fusion.push_imu(imu(.01, 10))["reason"], "imu_duplicate_or_reordered")
        self.assertEqual(fusion.push_imu(imu(.02, 12))["reason"], "imu_sequence_gap")
        self.assertTrue(fusion.snapshot()["needs_reinitialize"])
        np.testing.assert_allclose(fusion.state.time_s, .01)
        fusion = make_filter()
        changed = imu(.01, 1)
        changed["epoch"] = "reboot"
        self.assertEqual(fusion.push_imu(changed)["reason"], "imu_epoch_changed")
        fusion = make_filter()
        self.assertEqual(fusion.push_imu(imu(.2, 1))["reason"], "imu_time_gap")
        future = batch(.1, [observation(config_dict(), "left", "1", np.zeros(3))])
        fusion = make_filter()
        self.assertEqual(fusion.push_bearings(future)["reason"], "bearing_future")

    def test_motion_window_and_timing_uncertainty_increase_noise(self):
        fusion = make_filter(v=[.2, 0., 0.])
        self.advance(fusion, .8)
        item = observation(config_dict(), "left", "1", np.array([.1, 0., 0.]))
        result = fusion.push_bearings(batch(.5, [item], width=.5, timing_uncertainty_s=.02))
        self.assertTrue(result["accepted"])
        details = fusion.snapshot()["last_optical_noise"][0]
        self.assertGreater(details["effective_sigma_rad"], item["sigma_rad"])
        self.assertGreater(details["window_motion_sigma_rad"], 0.)
        self.assertGreater(details["timing_sigma_rad"], 0.)

    def test_covariance_psd_and_bias_correction(self):
        fusion = make_filter()
        cfg = config_dict()
        bias = np.array([.04, -.03, .015])
        for i in range(1, 801):
            fusion.push_imu(imu(i/100., i, tuple(bias+[0., 0., 9.80665])))
            if i % 20 == 0:
                items = [observation(cfg, e, b, np.zeros(3), sigma=.001)
                         for e in ("left", "right") for b in ("1", "2", "3")]
                self.assertTrue(fusion.push_bearings(batch(i/100., items))["accepted"])
        self.assertLess(np.linalg.norm(fusion.state.p), .02)
        self.assertLess(np.linalg.norm(fusion.state.ba-bias), np.linalg.norm(bias))
        self.assertGreaterEqual(np.linalg.eigvalsh(fusion.state.P)[0], -1e-12)
        self.assertAlmostEqual(np.linalg.norm(fusion.state.q), 1., places=12)


if __name__ == "__main__":
    unittest.main()
