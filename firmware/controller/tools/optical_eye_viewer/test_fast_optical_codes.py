"""Synthetic fast-frequency checks. No network or physical LED access.

These test numerical ID separation and window latency, not bench accuracy.
The ADC channels have staggered timestamps, jitter, noise and a DC drift.
"""
import copy
import math
import random
import unittest

from optical_codes import FAST_FREQUENCIES, QUADRANT_CHANNELS, config_from_led, decode


AMPLITUDES_ABCD = {8: (.004, .006, .009, .003), 13: (.007, .003, .005, .009)}


def fast_signal(enabled=(8, 13), *, duration=2., rate=48., noise=.00015,
                scale=1., seed=1947, start_s=100., quantized=False, gate=None):
    rng = random.Random(seed)
    frames = []
    for i in range(math.ceil(duration * rate)):
        times = [round((start_s + i / rate + ch * .0044 + rng.uniform(-.00025, .00025)) * 1e6)
                 for ch in range(4)]
        values = []
        for ch, stamp in enumerate(times):
            t = stamp / 1e6 - start_s
            quadrant = QUADRANT_CHANNELS.index(ch)
            value = .9 + .0003 * t + rng.gauss(0, noise)
            for hz in enabled if gate is None or gate(t) else ():
                phase = 2 * math.pi * hz * t + .7
                if quantized:
                    # Quantize phase to 64 bins and LED level to 0..8, matching
                    # the finite envelope resolution rather than ideal light.
                    phase = math.floor((phase / (2 * math.pi) % 1) * 64) * 2 * math.pi / 64
                    wave = 2 * math.floor(4 * (1 + math.cos(phase)) + .5) / 8 - 1
                else:
                    wave = math.sin(phase)
                value -= scale * AMPLITUDES_ABCD[hz][quadrant] * wave
            values.append(round(value * 8388608 / 2.8))
        frames.append({'eye': 0, 'seq': i + 1, 'boot_id': 77,
                       'raw': values, 'read_us_ch': times})
    return frames


def fast_decode(frames):
    return decode(frames, frequencies=FAST_FREQUENCIES, window_s=.75)


def detected(result):
    return [item['frequency_hz'] for item in result.get('ids', []) if item['present']]


class FastOpticalCodeTests(unittest.TestCase):
    def test_noisy_staggered_off_single_and_both_ids(self):
        for enabled in ((), (8,), (13,), (8, 13)):
            with self.subTest(enabled=enabled):
                result = fast_decode(fast_signal(enabled))
                self.assertTrue(result['valid'], result)
                self.assertEqual(detected(result), list(enabled))
                self.assertGreater(result['sample_rate_hz'], 47)

    def test_independent_quadrant_distribution_and_uncertainty(self):
        frames = fast_signal()
        before = copy.deepcopy(frames)
        result = fast_decode(frames)
        self.assertEqual(frames, before, 'decoder must not modify recorded samples')
        for item in result['ids']:
            a, b, c, d = AMPLITUDES_ABCD[item['frequency_hz']]
            total = a + b + c + d
            self.assertAlmostEqual(item['u'], (a + b - c - d) / total, delta=.015)
            self.assertAlmostEqual(item['v'], (b + c - a - d) / total, delta=.015)
            for fitted, expected in zip(item['amplitude_abcd_v'], (a, b, c, d)):
                self.assertAlmostEqual(fitted, expected, delta=.00025)
            self.assertGreater(item['u_std'], 0)
            self.assertGreater(item['v_std'], 0)
            self.assertGreater(item['amplitude_to_uncertainty'], 6)

    def test_quantized_envelope_remains_separable(self):
        result = fast_decode(fast_signal(quantized=True))
        self.assertTrue(result['valid'], result)
        self.assertEqual(detected(result), [8., 13.])

    def test_weak_light_detection_and_below_floor_rejection(self):
        weak = fast_decode(fast_signal(scale=.1, noise=.000025))
        self.assertEqual(detected(weak), [8., 13.])
        too_weak = fast_decode(fast_signal(scale=.003, noise=.00001))
        self.assertTrue(too_weak['valid'])
        self.assertEqual(detected(too_weak), [])
        for item in too_weak['ids']:
            self.assertIsNone(item['u'])
            self.assertIsNone(item['v'])
            self.assertGreaterEqual(item['threshold_v'], .0004)

    def test_sampling_rate_below_fast_gate_is_rejected(self):
        result = fast_decode(fast_signal(rate=35))
        self.assertFalse(result['valid'])
        self.assertEqual(result['reason'], 'sample_rate_low')
        self.assertLess(result['sample_rate_hz'], 3 * 13)

    def test_short_window_saturation_gap_and_restart_are_rejected(self):
        self.assertEqual(fast_decode(fast_signal(duration=.4))['reason'], 'warming_up')
        saturated = fast_signal()
        saturated[-1]['raw'][0] = 0
        self.assertEqual(fast_decode(saturated)['reason'], 'saturated')
        missing = fast_signal()
        del missing[-12:-2]
        self.assertEqual(fast_decode(missing)['reason'], 'sample_gap')
        sequence = fast_signal()
        sequence[-3]['seq'] += 1
        self.assertEqual(fast_decode(sequence)['reason'], 'sequence_gap')
        reboot = fast_signal()
        reboot[-2]['boot_id'] = 78
        self.assertEqual(fast_decode(reboot)['reason'], 'restarted')

    def test_window_measurement_time_is_midpoint_not_newest_frame(self):
        result = fast_decode(fast_signal())
        self.assertTrue(result['valid'])
        midpoint = (result['window_start_us'] + result['window_end_us']) / 2
        self.assertEqual(result['measurement_time_us'], midpoint)
        self.assertAlmostEqual(result['estimate_delay_ms'], result['seconds'] * 500)
        self.assertGreater(result['estimate_delay_ms'], 350)
        self.assertLess(result['estimate_delay_ms'], 390)
        self.assertEqual(result['nominal_window_s'], .75)

    def test_first_valid_window_and_on_off_response_are_bounded(self):
        rate = 48
        steady = fast_signal(duration=1.2, rate=rate)
        first = next(fast_decode(steady[:n]) for n in range(1, len(steady) + 1)
                     if fast_decode(steady[:n])['valid'])
        self.assertGreaterEqual(first['seconds'], .65)
        self.assertLess(first['seconds'], .70)
        self.assertEqual(detected(first), [8., 13.])

        on_s, off_s = 1.2, 2.4
        frames = fast_signal(duration=3.5, gate=lambda t: on_s <= t < off_s, noise=.00004)
        updates = []
        # About 10 Hz, as used by the live fast decoder worker.
        for n in range(34, len(frames) + 1, 5):
            result = fast_decode(frames[:n])
            updates.append((frames[n - 1]['read_us_ch'][-1] / 1e6 - 100., detected(result)))
        first_on = next(t for t, ids in updates if ids == [8., 13.])
        first_off = next(t for t, ids in updates if t > off_s and not ids)
        self.assertGreaterEqual(first_on, on_s)
        self.assertLessEqual(first_on - on_s, .75 + 5 / rate)
        self.assertLessEqual(first_off - off_s, .75 + 5 / rate)
        self.assertFalse(updates[-1][1])

    def test_default_decode_retains_legacy_frequencies_and_window(self):
        result = decode(fast_signal(duration=5.))
        self.assertTrue(result['valid'])
        self.assertEqual(result['frequencies_hz'], [3., 7.])
        self.assertEqual(result['nominal_window_s'], 4.)
        self.assertEqual(detected(result), [])

    def test_config_uses_acknowledged_fast_metadata(self):
        config = config_from_led({'profile': 'fast', 'command_id': 9, 'active': True,
            'phase_start_us': 100_000_000, 'waveform': 'cosine_quantized_64',
            'leds': [{'id': 1, 'frequency_hz': 8.}, {'id': 2, 'frequency_hz': 13.}]})
        self.assertTrue(config['valid'])
        self.assertEqual(config['frequencies_hz'], [8., 13.])
        self.assertEqual(config['window_s'], .75)
        self.assertEqual(config['update_interval_ms'], 100)
        self.assertEqual(config_from_led(None)['frequencies_hz'], [3., 7.])
        wrong = config_from_led({'profile': 'fast', 'leds': [{'frequency_hz': 3}, {'frequency_hz': 7}]})
        self.assertFalse(wrong['valid'])


if __name__ == '__main__':
    unittest.main()
