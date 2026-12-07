from collections import Counter
import math

class PressureProtocolError(ValueError):
    pass

class ApiPressureAdapter:
    def __init__(self, device_id, boot_id, density_kg_m3, surface_pa, max_age_s=0.16):
        if not isinstance(device_id, str) or not device_id or type(boot_id) is not int or boot_id < 0:
            raise ValueError('device and integer boot identity required')
        self.device_id, self.boot_id = device_id, boot_id
        self.density = self._number(density_kg_m3, 'density')
        self.surface = None if surface_pa is None else self._number(surface_pa, 'surface')
        self.max_age_s = self._number(max_age_s, 'max_age_s')
        if self.density <= 0 or self.max_age_s <= 0: raise ValueError('density and max age must be positive')
        self.stats = Counter(packets=0, accepted=0, duplicates=0, invalid=0, stale=0, faults=0, skipped_samples=0)
        self._seen = self._last = self._now = None
        self._watermark = None
        self._failed = False

    @staticmethod
    def _number(x, name):
        if isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x):
            raise PressureProtocolError('invalid ' + name)
        return x

    def push(self, payload, now_board_us):
        self.stats['packets'] += 1
        if self._failed: raise PressureProtocolError('adapter invalidated; create new instance')
        try:
            return self._push(payload, now_board_us)
        except (PressureProtocolError, KeyError, TypeError) as e:
            self.stats['faults'] += 1
            self._failed = True
            raise PressureProtocolError(str(e)) from e

    def _push(self, p, now):
        if not isinstance(p, dict): raise PressureProtocolError('payload must be object')
        if p.get('protocol') != 'dumbo_depth_v1' or p.get('device_id') != self.device_id or type(p.get('boot_id')) is not int or p['boot_id'] != self.boot_id:
            raise PressureProtocolError('protocol/device/boot mismatch')
        now = self._number(now, 'board now')
        if self._now is not None and now < self._now: raise PressureProtocolError('board upper time reversed')
        self._now = now
        surface = p.get('surface_pa') if 'surface_pa' in p else 'missing'
        if surface is not None: surface = self._number(surface, 'surface')
        if self._number(p.get('density_kg_m3'), 'density') != self.density or surface != self.surface:
            raise PressureProtocolError('pressure configuration changed')
        for k in ('valid', 'started', 'prom_valid', 'device_ack', 'recovering'):
            if type(p.get(k)) is not bool: raise PressureProtocolError('missing boolean ' + k)
        valid = p['valid'] and p['started'] and p['prom_valid'] and p['device_ack'] and not p['recovering']
        t, seq = p.get('sample_time_us'), p.get('sample_count')
        # Invalid snapshots can contain null measurements, but identity/order still matters when present.
        if t is not None:
            if type(t) is not int or t <= 0 or type(seq) is not int or not 0 < seq <= 0xffffffff or t > now:
                raise PressureProtocolError('invalid or future sample time/count')
            if self._watermark and (seq < self._watermark[1] or t < self._watermark[0] or ((seq == self._watermark[1]) != (t == self._watermark[0]))):
                raise PressureProtocolError('sample time/count reversed or inconsistent')
        elif valid:
            raise PressureProtocolError('missing sample time')
        elif type(seq) is not int or not 0 <= seq <= 0xffffffff:
            raise PressureProtocolError('invalid sample count')
        if not valid:
            if t is None and self._watermark and seq < self._watermark[1]:
                raise PressureProtocolError('sample count reversed on invalid snapshot')
            if t is not None:
                if self._seen and seq == self._seen[1]:
                    for key, old in (('pressure_pa', self._seen[2]), ('temperature_centi_c', self._seen[3])):
                        if p.get(key) is not None and p[key] != old: raise PressureProtocolError('rewritten invalid duplicate')
                self._watermark = (t, seq)
            self.stats['invalid'] += 1
            return None
        pressure = self._number(p.get('pressure_pa'), 'pressure')
        temp = self._number(p.get('temperature_centi_c'), 'temperature')
        age = self._number(p.get('age_ms'), 'age')
        elapsed_ms = (now-t)/1000
        # Firmware computes age using truncated milliseconds; the upper bound can only be later.
        if age < 0 or age > elapsed_ms + 1.001: raise PressureProtocolError('inconsistent age')
        record = (t, seq, pressure, temp)
        duplicate = self._seen is not None and seq == self._seen[1]
        if duplicate and record != self._seen: raise PressureProtocolError('rewritten duplicate sample')
        self._watermark = (t, seq)
        self._seen = record
        if age > self.max_age_s * 1000 or elapsed_ms > self.max_age_s * 1000:
            self.stats['stale'] += 1
            return None
        if duplicate:
            self.stats['duplicates'] += 1
            return None
        if self._last: self.stats['skipped_samples'] += seq - self._last[1] - 1
        self._last = record
        self.stats['accepted'] += 1
        return {'t_us': t, 'seq': seq, 'p': pressure, 'temp': temp,
                'quality_source': 'depth_api_v1', 'age_ms': age,
                'quality': {k:p[k] for k in ('valid','started','prom_valid','device_ack','recovering')}}


