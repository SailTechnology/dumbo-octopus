import math
import unittest

from optical_codes import decode


def frames(eyes=2, missing=False):
    output = []
    for n in range(1200):
        eye = n % eyes
        times = [round((n / 240 + k * .0007) * 1e6) for k in range(4)]
        raw = [round((.85 - sum((.012 + k * .002) * math.sin(2 * math.pi * f * t / 1e6)
                               for f in (3, 7, 11))) * 8388608 / 2.8)
               for k, t in enumerate(times)]
        output.append(dict(eye=eye, seq=n + 1, boot_id=1, raw=raw, read_us_ch=times))
    if missing:
        del output[700]
    return output


class GeneralizedCodes(unittest.TestCase):
    def test_three_beacons_and_two_interleaved_eyes(self):
        for eye in (0, 1):
            result = decode(frames(), eye=eye, frequencies=(3, 7, 11))
            self.assertTrue(result['valid'], result)
            self.assertEqual([x['id'] for x in result['ids'] if x['present']], [1, 2, 3])

    def test_real_missing_global_frame_is_rejected(self):
        self.assertEqual(decode(frames(missing=True), frequencies=(3, 7, 11))['reason'], 'sequence_gap')

    def test_single_frequency_does_not_index_a_second_id(self):
        result = decode(frames(1), frequencies=(3,))
        self.assertTrue(result['valid'], result)
        self.assertEqual(len(result['ids']), 1)


if __name__ == '__main__':
    unittest.main()
