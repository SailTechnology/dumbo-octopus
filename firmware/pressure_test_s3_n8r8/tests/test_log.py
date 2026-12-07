"""验证故障日志不会被报告为通过；不是实机/耐压验证。"""
import importlib.util
from pathlib import Path
import struct
import unittest
import zlib

spec=importlib.util.spec_from_file_location('reader',Path(__file__).parents[1]/'tools'/'read_log.py')
m=importlib.util.module_from_spec(spec); spec.loader.exec_module(m)

def record(seq, kind=2, **kw):
    w=[0]*64
    values={'magic':m.MAGIC,'version':1,'kind':kind,'seq':seq,'boot_id':42,
            'us_lo':int(seq*5e6),'reset_reason':1,'coverage':31,
            'detected_flash_bytes':8388608,'detected_psram_bytes':8388608,
            'stop_reason':1 if kind==3 else 0}
    values.update(kw)
    for k,v in values.items(): w[m.FIELDS.index(k)]=v
    raw=struct.pack('<64I',*w)
    return raw[:252]+struct.pack('<I',zlib.crc32(raw[:252]))

def good():
    return b''.join([record(0,1)]+[record(i) for i in range(1,13)]+[record(13,3)])

class LogTests(unittest.TestCase):
    def summary(self,b,expected=False): return m.summarize(*m.decode(b),expected)
    def test_completed_interval(self): self.assertEqual(self.summary(good())['conclusion'],'已记录区间未检测到错误')
    def test_bit_flip(self):
        b=bytearray(good()); b[270]^=1
        self.assertTrue(self.summary(b)['failures'])
    def test_torn_record(self): self.assertTrue(self.summary(good()+b'bad')['failures'])
    def test_missing_record(self):
        b=good(); self.assertTrue(self.summary(b[:256]+b[512:])['failures'])
    def test_erased_tail_allowed(self): self.assertFalse(self.summary(good()+b'\xff'*512)['failures'])
    def test_erased_internal_hole(self):
        b=good(); self.assertTrue(self.summary(b[:256]+b'\xff'*256+b[512:])['failures'])
    def test_memory_failure(self):
        b=good()[:-256]+record(13,3,psram_errors=1)
        self.assertTrue(self.summary(b)['failures'])
    def test_unfinished_is_not_pass(self): self.assertEqual(self.summary(good()[:-256])['conclusion'],'证据不完整')
    def test_power_cycle_requires_annotation(self):
        b=good()+record(14,4,boot_id=43,us_lo=1000000)
        self.assertEqual(self.summary(b)['conclusion'],'证据不完整')
        self.assertEqual(self.summary(b,True)['conclusion'],'已记录区间未检测到错误')
    def test_brownout_never_excused(self):
        b=good()+record(14,4,boot_id=43,reset_reason=9,us_lo=1000000)
        self.assertTrue(self.summary(b,True)['failures'])
    def test_empty_no_pass(self): self.assertEqual(self.summary(b'\xff'*256)['conclusion'],'证据不完整')
    def test_float_vector(self): self.assertEqual(sum(i*.5 for i in range(1,257)),16448.0)
    def test_integer_vector(self):
        x=0x12345678
        for _ in range(4096):
            x^=(x<<13)&0xffffffff; x^=x>>17; x^=(x<<5)&0xffffffff
        self.assertEqual(x,0xf6e37410)

if __name__=='__main__': unittest.main()
