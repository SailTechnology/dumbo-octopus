"""DAQ-6606 input only: vendor-verified 8-channel/1 kHz commands.

Raw USB transfers and all ADC payload bytes are retained. Force conversion uses
the user's sensitivity, without tare or an assumed robot-axis mapping.
"""
import csv
import hashlib
import json
import math
import os
import struct
import threading
import time
import uuid
from collections import deque
from datetime import datetime, timezone
from pathlib import Path

START = bytes.fromhex('aa000000e80000bb')
STOP = bytes.fromhex('aa000000000000bb')
SERIAL = '20251124'
RATE = 1000
VENDOR_DLL_SHA256 = '8dca32f5eab42091fbc6d25c73eef84bed471aee9b48ef3bd6ba55c2f5c7fd7c'


def unpack_usb(data, packet_size=512):
    """Each FTDI bulk packet has two status bytes; they are not ADC data."""
    result = bytearray()
    statuses = []
    for offset in range(0, len(data), packet_size):
        packet = data[offset:offset + packet_size]
        if len(packet) < 2:
            raise ValueError('USB 状态头不完整')
        statuses.append(packet[:2].hex())
        result.extend(packet[2:])
    return bytes(result), statuses


def vendor_volts(code):
    # Exact manufacturer DLL behavior, including its 0x8000 boundary.
    # Rails are flagged separately and never presented as valid force.
    return (code if code <= 32768 else code - 65535) / 32768 * 10


def at_rail(code):
    return 32767 <= code <= 32769


def coordinate_values(channel_values, axis_map):
    """Only confirmed signs become named force components; retain provisional channels."""
    if axis_map is None:
        return list(channel_values), [None] * 3
    display, confirmed = [], []
    for axis in axis_map:
        value = channel_values[axis['channel'] - 1]
        known = axis['verified'] and axis['sign'] in (-1, 1)
        component = value * axis['sign'] if known and value is not None else None
        display.append(component if known else value)
        confirmed.append(component)
    return display, confirmed


class DaqRecorder:
    def __init__(self, session, calibration, device_factory=None):
        sensitivity = calibration['sensitivity_mN_per_V']
        if not isinstance(sensitivity, (float, int)) or not math.isfinite(sensitivity) or sensitivity <= 0:
            raise ValueError('无效测力灵敏度')
        if calibration.get('channels') != [1, 2, 3]:
            raise ValueError('当前接口要求 CH1、CH2、CH3；轴映射尚待实物确认')
        self.calibration = dict(calibration)
        self.axis_map = calibration.get('axis_map')
        self.axes = ['CH1', 'CH2', 'CH3']
        self.axis_note = '轴向未核实'
        if self.axis_map is not None:
            if (len(self.axis_map) != 3 or
                    [a.get('axis') for a in self.axis_map] != ['X', 'Y', 'Z'] or
                    sorted(a.get('channel', 0) for a in self.axis_map) != [1, 2, 3] or
                    any(a.get('sign') not in (-1, 1, None) or type(a.get('verified')) is not bool or
                        (a['verified'] and a['sign'] is None) for a in self.axis_map)):
                raise ValueError('坐标映射无效：未核验的极性不可作为有效分力')
            self.axes = [('F' + a['axis'].lower()) if a['verified'] else
                         f"CH{a['channel']}（{a['axis']}待验）" for a in self.axis_map]
            self.axis_note = '；'.join(f"+{a['axis']} {a['positive_direction']}" +
                                      ('' if a['verified'] else '（极性待验）') for a in self.axis_map)
        self.sensitivity = sensitivity
        self.session = Path(session)
        self.path = self.session / 'USB采集' / (datetime.now().strftime('%Y%m%d_%H%M%S_') + uuid.uuid4().hex[:8])
        self.path.mkdir(parents=True)
        self.rows = deque(maxlen=65000)
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.ready = threading.Event()
        self.error = None
        self.stop_error = None
        self.count = 0
        self.last_new = None
        self.t0 = None
        self.last_rails = []
        self.rail_counts = [0] * 8
        self.status_errors = 0
        self.running = False
        self.device_factory = device_factory
        self.meta = dict(device='USB DAQ-6606', serial=SERIAL, interface=0,
                         nominal_rate_hz=RATE, channels=8, range_v=10,
                         calibration=self.calibration, vendor_dll_sha256=VENDOR_DLL_SHA256,
                         start_command=START.hex(), stop_command=STOP.hex(),
                         time_basis='sample index / nominal rate; host timestamps separately; no device counter or timestamp',
                         loss_detection='USB status errors and partial frames only; loss without a device counter is not measurable',
                         start_utc=datetime.now(timezone.utc).isoformat(), state='opening')
        self._metadata()
        self.thread = threading.Thread(target=self._run, name='daq6606-recorder', daemon=True)
        self.thread.start()
        if not self.ready.wait(5):
            self.stop_event.set()
            self.thread.join(4)
            raise ValueError('USB 打开超时；正在清理采集连接')
        if self.error:
            # The device can fail just after signalling ready. Complete STOP and
            # metadata finalization before reporting startup failure to callers.
            self.thread.join(4)
            raise ValueError(self.error)

    def _metadata(self):
        tmp = self.path / 'metadata.tmp'
        tmp.write_text(json.dumps(self.meta, ensure_ascii=False, indent=2), encoding='utf-8')
        tmp.replace(self.path / 'metadata.json')

    def _run(self):
        device = None
        claimed = False
        attempted_start = False
        raw_sha, adc_sha = hashlib.sha256(), hashlib.sha256()
        raw_size = adc_size = 0
        pending = b''
        files = []
        try:
            import libusb_package
            import usb.core
            import usb.util
            # Never probe unrelated serial devices or change EEPROM/bit mode.
            device = self.device_factory() if self.device_factory else libusb_package.find(
                idVendor=0x0403, idProduct=0x6010, serial_number=SERIAL)
            if device is None or device.serial_number != SERIAL or device.product != 'USB DAQ-6606':
                raise ValueError('未找到已核对的 USB DAQ-6606（20251124）')
            usb.util.claim_interface(device, 0)
            claimed = True
            for name, mode in [('usb_transfers.bin', 'wb'), ('adc_payload.bin', 'wb'),
                               ('transfers.jsonl', 'w'), ('samples.csv', 'w')]:
                files.append((self.path / name).open(mode, buffering=262144))
            raw_file, adc_file, transfer_file, csv_file = files
            writer = csv.writer(csv_file)
            writer.writerow(['sample_index', 'nominal_time_s', 'host_receive_elapsed_s'] +
                            [f'CH{i+1}_vendor_V' for i in range(8)] +
                            [f'CH{i+1}_mN_untared' for i in range(3)] + ['rail_mask', 'usb_status_error'] +
                            ['Fx_mN_untared', 'Fy_mN_untared', 'Fz_mN_untared'])
            device.ctrl_transfer(0x40, 0, 0, 1, None, 1000)  # vendor FT_ResetDevice
            device.ctrl_transfer(0x40, 9, 1, 1, None, 1000)  # FT_SetLatencyTimer(1)
            device.write(2, STOP, 1000)
            device.ctrl_transfer(0x40, 0, 1, 1, None, 1000)
            device.ctrl_transfer(0x40, 0, 2, 1, None, 1000)
            self.t0 = time.monotonic()
            self.meta['trigger_before_monotonic_ns'] = time.monotonic_ns()
            self.meta['trigger_before_unix_ns'] = time.time_ns()
            attempted_start = True
            if device.write(2, START, 1000) != len(START):
                raise ValueError('采集启动命令写入不完整')
            self.meta['trigger_after_unix_ns'] = time.time_ns()
            self.meta['trigger_after_monotonic_ns'] = time.monotonic_ns()
            self.running = True
            self.meta['state'] = 'recording'
            self._metadata()
            self.ready.set()
            last_flush = time.monotonic()
            while not self.stop_event.is_set():
                try:
                    data = bytes(device.read(0x81, 16384, timeout=250))
                except usb.core.USBTimeoutError:
                    continue
                elapsed = time.monotonic() - self.t0
                raw_file.write(data)
                raw_sha.update(data)
                payload, statuses = unpack_usb(data)
                status_error = any(int(s[2:], 16) & 0x9e for s in statuses)
                transfer_file.write(json.dumps(dict(host_elapsed_s=elapsed, raw_offset=raw_size,
                    raw_bytes=len(data), payload_offset=adc_size, payload_bytes=len(payload), status=statuses)) + '\n')
                raw_size += len(data)
                adc_size += len(payload)
                adc_file.write(payload)
                adc_sha.update(payload)
                pending += payload
                frames = len(pending) // 16
                if frames:
                    with self.lock:
                        for codes in struct.iter_unpack('>8H', pending[:frames * 16]):
                            volts = [vendor_volts(v) for v in codes]
                            rails = [at_rail(v) for v in codes]
                            force = [None if rails[i] or status_error else volts[i] * self.sensitivity for i in range(3)]
                            displayed, components = coordinate_values(force, self.axis_map)
                            t = self.count / RATE
                            mask = sum(1 << i for i, v in enumerate(rails) if v)
                            writer.writerow([self.count, f'{t:.3f}', f'{elapsed:.9f}'] +
                                [f'{v:.10f}' for v in volts] +
                                ['' if v is None else f'{v:.9f}' for v in force] + [mask, int(bool(status_error))] +
                                ['' if v is None else f'{v:.9f}' for v in components])
                            self.rows.append([t, *displayed, bool(status_error)])
                            self.count += 1
                            self.rail_counts = [a + int(b) for a, b in zip(self.rail_counts, rails)]
                            self.last_rails = [i+1 for i, v in enumerate(rails[:3]) if v]
                        self.last_new = time.monotonic()
                    pending = pending[frames * 16:]
                if status_error:
                    self.status_errors += 1
                    raise ValueError('USB 报告传输错误；原始数据已保留，停止本段避免通道错位')
                if time.monotonic() - last_flush >= 1:
                    for file in files:
                        file.flush()
                        os.fsync(file.fileno())
                    self.meta.update(samples=self.count, rail_counts=self.rail_counts)
                    self._metadata()
                    last_flush = time.monotonic()
        except Exception as exc:
            self.error = str(exc) or type(exc).__name__
        finally:
            if device is not None and attempted_start:
                try:
                    if device.write(2, STOP, 1000) != len(STOP):
                        raise ValueError('停止指令写入不完整')
                    self.meta['stop_sent'] = True
                except Exception as exc:
                    self.stop_error = str(exc)
            if device is not None:
                try:
                    if claimed:
                        usb.util.release_interface(device, 0)
                    usb.util.dispose_resources(device)
                except Exception as exc:
                    self.error = self.error or str(exc)
            for file in files:
                try:
                    file.flush()
                    os.fsync(file.fileno())
                    file.close()
                except Exception as exc:
                    self.error = self.error or str(exc)
            self.running = False
            self.meta.update(state='error' if self.error or self.stop_error else 'stopped',
                samples=self.count, rail_counts=self.rail_counts, trailing_bytes=len(pending),
                usb_status_errors=self.status_errors, error=self.error, stop_error=self.stop_error,
                end_utc=datetime.now(timezone.utc).isoformat(), usb_bytes=raw_size, adc_bytes=adc_size,
                usb_sha256=raw_sha.hexdigest(), adc_sha256=adc_sha.hexdigest())
            try:
                self._metadata()
            finally:
                self.ready.set()

    def stop(self):
        self.stop_event.set()
        self.thread.join(4)
        if self.thread.is_alive():
            raise ValueError('USB 尚未完成停止与落盘，请稍后重试')
        if self.stop_error:
            raise ValueError('停止命令失败：' + self.stop_error)

    def snapshot(self, seconds, envelope):
        with self.lock:
            rows = list(self.rows)
            count, rails = self.count, list(self.last_rails)
            age = None if self.last_new is None else time.monotonic() - self.last_new
        signal = 'error' if self.error else 'stale' if not self.running or age is not None and age > 2 else 'waiting' if age is None else 'live'
        warning = '；'.join(f'CH{i} 满量程，力值无效' for i in rails)
        return dict(mode='usb', signal=signal, points=envelope(rows, seconds),
            latest=rows[-1] if rows else None, count=count, age=age, gaps=None,
            error=self.error, warning=warning, running=self.running, file=str(self.path),
            axes=self.axes, unit='mN',
            note=f'{self.sensitivity} mN/V · 未归零 · {self.axis_note}',
            loss_note='设备无序号，不能确认丢样数', optical=None)
