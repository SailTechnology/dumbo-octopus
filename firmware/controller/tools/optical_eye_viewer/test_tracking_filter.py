"""Offline temporal, robustness and smoothing checks; no hardware access."""
import copy
import math
import random
import unittest

from tracking_filter import TrackingFilter, _CVTrack


def observation(uv=(.08, -.04), xyz=(0., 0., 100.), snr=30.):
    codes = {"valid": True, "reason": "ok", "seconds": .75,
             "near_rail_fraction_abcd": [0.] * 4,
             "ids": [{"id": i, "present": True, "u": uv[0], "v": uv[1],
                      "amplitude_to_uncertainty": snr} for i in (1, 2)]}
    position = {"valid": True, "reason": "ok", "xyz_mm": list(xyz),
                "distance_mm": math.sqrt(sum(x*x for x in xyz)), "separation_deg": 20.,
                "calibrated": False, "model": "nominal_air_equal_range"}
    return codes, position


def update(tracker, t=10., uv=(.08, -.04), xyz=(0., 0., 100.), **kwargs):
    codes, position = observation(uv, xyz)
    return tracker.update(codes, position, sample_time_s=t, window_end_s=t+.375,
                          now_s=t+.40, session_key=kwargs.pop("session_key", ("board", 1, 1)), **kwargs)


class TrackingTests(unittest.TestCase):
    def test_stationary_noise_is_reduced_without_changing_raw_records(self):
        rng = random.Random(457)
        tracker = TrackingFilter()
        raw_error, smooth_error, raw_uv_error, smooth_uv_error = [], [], [], []
        for i in range(160):
            uv = (.08+rng.gauss(0,.025), -.04+rng.gauss(0,.025))
            xyz = (rng.gauss(0,4), rng.gauss(0,4), 100+rng.gauss(0,16))
            codes, position = observation(uv, xyz)
            before = copy.deepcopy((codes, position))
            t = 10+i*.1
            result = tracker.update(codes, position, sample_time_s=t,
                window_end_s=t+.375, now_s=t+.40, session_key="one")
            self.assertEqual((codes, position), before)
            if i > 20 and result["position"]["valid"] and result["codes"]["ids"][0]["present"]:
                raw_error.append((xyz[2]-100)**2)
                smooth_error.append((result["position"]["xyz_mm"][2]-100)**2)
                raw_uv_error.append((uv[0]-.08)**2)
                smooth_uv_error.append((result["codes"]["ids"][0]["u"]-.08)**2)
        self.assertGreater(len(raw_error), 100)
        self.assertLess(sum(smooth_error), .7*sum(raw_error))
        self.assertLess(sum(smooth_uv_error), .7*sum(raw_uv_error))

    def test_irregular_timestamps_track_velocity_at_window_center(self):
        tracker = TrackingFilter()
        t = 10.
        for i in range(70):
            t += (.07, .11, .16)[i%3]
            x = 12*(t-10)
            result = update(tracker, t, xyz=(x, 0, 100))
        self.assertTrue(result["position"]["valid"])
        self.assertAlmostEqual(result["position"]["xyz_mm"][0], x, delta=2.)
        self.assertAlmostEqual(result["position"]["tracking"]["velocity"][0], 12, delta=3.)
        self.assertEqual(result["timing"]["output_time_s"], t)
        self.assertAlmostEqual(result["timing"]["window_center_delay_s"], .375)
        self.assertAlmostEqual(result["timing"]["measurement_age_s"], .4)
        self.assertEqual(result["timing"]["prediction_s"], 0.)

    def test_duplicate_timestamp_does_not_reapply_measurement(self):
        tracker = TrackingFilter()
        update(tracker)
        first = update(tracker, 10.1, xyz=(1,2,103))
        again = update(tracker, 10.1, xyz=(40,30,180))
        self.assertTrue(again["timing"]["measurement_reused"])
        self.assertFalse(again["position"]["tracking"]["updated"])
        self.assertEqual(first["position"]["xyz_mm"], again["position"]["xyz_mm"])
        self.assertEqual(first["position"]["tracking"]["variance"], again["position"]["tracking"]["variance"])

    def test_outlier_rejection_and_consistent_new_location_reacquisition(self):
        track = _CVTrack(2, .001, .001)
        for i in range(20):
            track.update([0.,0.], i*.1, [.001**2]*2, 1., .75)
        spike = track.update([.7,-.6], 2., [.001**2]*2, 1., .75)
        self.assertFalse(spike["valid"])
        self.assertNotIn("values", spike)
        recovered = track.update([0.,0.], 2.1, [.001**2]*2, 1., .75)
        self.assertTrue(recovered["valid"])
        for i, values in enumerate(([.5,.4],[.501,.399],[.499,.401])):
            changed = track.update(values, 2.2+i*.1, [.001**2]*2, 1., .75)
        self.assertTrue(changed["valid"])
        self.assertEqual(changed["reason"], "reacquired")
        self.assertAlmostEqual(changed["values"][0], .499)

    def test_stale_invalid_and_missing_id_clear_drawable_position(self):
        tracker = TrackingFilter()
        update(tracker)
        codes, position = observation()
        invalid = tracker.update(codes, position, sample_time_s=10.1,
            window_end_s=10.475, now_s=12.1, session_key=("board",1,1))
        self.assertEqual(invalid["position"]["reason"], "stale")
        self.assertNotIn("xyz_mm", invalid["position"])
        recovered = update(tracker, 12.2, xyz=(30,0,90))
        self.assertEqual(recovered["position"]["xyz_mm"], [30,0,90])
        codes["ids"][1]["present"] = False
        missing = tracker.update(codes, position, sample_time_s=12.3,
            window_end_s=12.675, now_s=12.7, session_key=("board",1,1))
        self.assertFalse(missing["position"]["valid"])
        self.assertNotIn("xyz_mm", missing["position"])
        codes["valid"], codes["reason"] = False, "saturated"
        saturated = tracker.update(codes, position, sample_time_s=12.4,
            window_end_s=12.775, now_s=12.8, session_key=("board",1,1))
        self.assertEqual(saturated["position"]["reason"], "saturated")
        self.assertNotIn("xyz_mm", saturated["position"])

    def test_boot_change_reinitializes_and_time_reversal_is_invalid(self):
        tracker = TrackingFilter()
        update(tracker, 50.)
        reboot = update(tracker, 1., xyz=(40,20,80), session_key=("board",2,2))
        self.assertEqual(reboot["position"]["xyz_mm"], [40,20,80])
        backwards = update(tracker, .9, session_key=("board",2,2))
        self.assertFalse(backwards["position"]["valid"])
        self.assertEqual(backwards["position"]["reason"], "time_reversed")
        self.assertNotIn("xyz_mm", backwards["position"])

    def test_imu_adapts_noise_without_integrating_or_rotating_position(self):
        tracker = TrackingFilter()
        for i in range(40):
            t = 10+i*.1
            imu = {"fresh": True, "sample_time_s": t+.35, "age_s": .05,
                   "gyro_rps": [1.,0.,0.], "accel_mps2": [12.,0.,0.]}
            result = update(tracker, t, imu=imu)
            self.assertEqual(result["position"]["xyz_mm"], [0.,0.,100.])
        self.assertTrue(result["imu"]["used"])
        self.assertGreater(result["imu"]["process_noise_factor"], 1.)
        self.assertGreater(result["imu"]["depth_noise_factor"], 1.)
        self.assertFalse(result["imu"]["acceleration_integrated"])
        self.assertFalse(result["position"]["tilt_corrected"])
        imu["age_s"] = 2.
        ignored = update(tracker, 14., imu=imu)
        self.assertFalse(ignored["imu"]["used"])

    def test_covariance_remains_positive_and_quality_changes_weights(self):
        track = _CVTrack(3, 100., 20.)
        for i in range(100):
            track.update([math.sin(i*.2),0.,100.], i*.1, [4.,4.,64.], 1., .75)
            for p00,p01,p11 in track.covariance:
                self.assertGreater(p00, 0)
                self.assertGreater(p11, 0)
                self.assertGreaterEqual(p00*p11-p01*p01, -1e-8)
        strong = TrackingFilter._direction_variance({"u":.1,"v":.1,"amplitude_to_uncertainty":50})
        weak = TrackingFilter._direction_variance({"u":.1,"v":.1,"amplitude_to_uncertainty":8})
        self.assertGreater(weak[0], strong[0])


if __name__ == "__main__":
    unittest.main()
