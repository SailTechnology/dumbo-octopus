import copy
import importlib.util
from pathlib import Path
import struct
import sys
import unittest
import zlib

sys.path.insert(0,str(Path(__file__).parents[1]/'tools'))
import wifi_log
from read_log import decode, MAGIC

def anchor(mid, device, rtt=2000000):
    return {'host_identity':{'host':'test-host','platform':'Linux','os_boot_id':'a'},
            'selected':{'mac':'aabbccddeeff','boot_id':42,'host_mid_ns':mid,
                        'device_mid_us':device,'host_rtt_ns':rtt}}

class ClockTests(unittest.TestCase):
    def test_known_positive_drift(self):
        r=wifi_log.compare_anchors(anchor(1000000000,1000000),
                                  anchor(3601000000000,3601360000))
        self.assertAlmostEqual(r['relative_ppm'],100,places=5)
        lo,hi=r['network_only_interval_ppm']
        self.assertLess(lo,100); self.assertGreater(hi,100)
    def test_reset_rejected(self):
        a=anchor(1,1); b=anchor(1000000001,1000001); b['selected']['boot_id']=43
        with self.assertRaises(ValueError): wifi_log.compare_anchors(a,b)
    def test_host_restart_rejected(self):
        a=anchor(1,1); b=anchor(1000000001,1000001); b['host_identity']['os_boot_id']='b'
        with self.assertRaises(ValueError): wifi_log.compare_anchors(a,b)
    def test_network_uncertainty_rejected(self):
        with self.assertRaises(ValueError): wifi_log.compare_anchors(anchor(1,1),anchor(1001,2))
    def test_raw_clock_ratios(self):
        w=[0]*64; w[0]=MAGIC; w[1]=1; w[2]=2; w[48]=307200; w[49]=614400
        w[50]=123; w[51]=1; w[53]=1024; w[54]=1
        raw=struct.pack('<64I',*w); raw=raw[:252]+struct.pack('<I',zlib.crc32(raw[:252]))
        rows,bad=decode(raw)
        self.assertFalse(bad)
        self.assertEqual(rows[0]['xtal_over_rc_slow'],300)
        self.assertEqual(rows[0]['xtal_over_rc_fast_div256'],600)
        self.assertEqual(rows[0]['rc_fast_over_rc_slow'],128)
        self.assertEqual(rows[0]['rtc_raw_ticks'],2**32+123)
    def test_common_drift_cannot_self_prove_absolute_time(self):
        fx,slow,fast=40e6,136e3,17.5e6
        ratios=lambda x,s,f:(x/s,256*x/f,f/s)
        base=ratios(fx,slow,fast)
        shifted=ratios(fx*1.01,slow*1.01,fast*1.01)
        for a,b in zip(base,shifted): self.assertAlmostEqual(a,b)

if __name__=='__main__': unittest.main()
