"""Offline PTK protocol codecs recovered from vendor PC applications.

No serial imports, device enumeration, firmware flashing, or physical I/O.
Three protocol families are deliberately separate. Values are wire/UI values,
not measured angles, torque, or verified PTK9492MG-D defaults.
"""
import argparse
from dataclasses import asdict, dataclass
import json
from pathlib import Path
import struct

AF_READ_REGISTERS = (0x38, 0x3d, 0x3f, 0x50, 0x51, 0x52, 0x53, 0x54)
AF_WRITE_REGISTERS = (0x01, 0x05, 0x12, 0x18, 0x40, 0x41, 0x42, 0x43, 0x44, 0x45, 0x48, 0x46)
BLOCK_READ_REQUEST = bytes.fromhex('81 00 00 81')
BLOCK_WRITE_ACK = bytes.fromhex('80 80 80 80')
HOST_FORMATS = {
    'legacy': {'baud': 111100, 'data_bits': 8, 'parity': 'N', 'stop_bits': 2},
    'qt_v1': {'baud': 115200, 'data_bits': 8, 'parity': 'N', 'stop_bits': 1},
    'v2_1_3': {'baud': 115200, 'data_bits': 8, 'parity': 'N', 'stop_bits': 2},
}


def integer(value, maximum, label):
    if type(value) is not int or not 0 <= value <= maximum:
        raise ValueError(f'{label}: expected integer in 0..{maximum}')
    return value


def checksum(frame, start=0, correction=0):
    return (sum(frame[start:]) + correction) & 255


def encode_af_request(register, data0=0, data1=0):
    """10-byte request. Bytes 2/3 are length=0x000a, not a R/W opcode."""
    integer(register, 255, 'register')
    integer(data0, 65535, 'data0')
    integer(data1, 65535, 'data1')
    frame = b'\xaf\xfa\x00\x0a' + bytes([register]) + struct.pack('>HH', data0, data1)
    return frame + bytes([checksum(frame, 2)])


def decode_af(frame):
    if len(frame) not in (9, 10) or frame[:2] != b'\xaf\xfa':
        raise ValueError('AF frame: expected header AF FA and length 9 or 10')
    if int.from_bytes(frame[2:4], 'big') != len(frame):
        raise ValueError('AF frame: inconsistent length field')
    if checksum(frame[:-1], 2) != frame[-1]:
        raise ValueError('AF frame: invalid checksum')
    start = 5 if len(frame) == 10 else 4
    data0, data1 = struct.unpack_from('>HH', frame, start)
    return {'family': 'af', 'kind': 'request' if len(frame) == 10 else 'response',
            'register': frame[4] if len(frame) == 10 else None,
            'data0': data0, 'data1': data1}


@dataclass(frozen=True)
class ModernParameters:
    min_angle: int
    max_angle: int
    neutral: int
    min_pulse_us: int
    max_pulse_us: int
    deadband: int
    stall_time_ms: int
    stall_power: int
    gain: int
    damping: int
    soft_start: int
    max_power: int
    inversion: int

    def validate(self, family):
        for name in ('min_angle', 'max_angle', 'neutral', 'min_pulse_us', 'max_pulse_us'):
            integer(getattr(self, name), 65535, name)
        for name in ('deadband', 'gain', 'damping', 'soft_start', 'max_power'):
            integer(getattr(self, name), 255, name)
        integer(self.stall_power, 15 if family == 'block' else 819, 'stall_power')
        integer(self.inversion, 1, 'inversion')
        integer(self.stall_time_ms, 25500 if family == 'block' else 65535, 'stall_time_ms')
        if family == 'block' and (self.deadband > 13 or self.stall_time_ms % 100):
            raise ValueError('Block family requires deadband 0..13 and stall_time_ms in 100 ms steps')
        if family == 'af':
            for name in ('min_pulse_us', 'max_pulse_us'):
                if getattr(self, name) > 16383:
                    raise ValueError(f'{name} * 4 exceeds wire uint16')
            if self.max_power > 819:
                raise ValueError('max_power * 80 exceeds wire uint16')


def decode_block_payload(raw):
    if len(raw) != 35:
        raise ValueError('Block family requires exactly 35 raw parameter bytes')
    be16 = lambda offset: int.from_bytes(raw[offset:offset+2], 'big')
    return ModernParameters(be16(12), be16(8), be16(10), be16(6), be16(2),
        raw[19] & 15, raw[14]*100, raw[15] >> 4, raw[0], raw[1],
        (raw[24] & 0xf0) | (raw[28] >> 4), raw[22], (raw[27] >> 4) & 1)


def patch_block_payload(raw, params):
    """Match v2.1.3's packer. Requires a saved readback, preserves its opaque bytes.

    Vendor exceptions: byte 19's high nibble is recomputed; byte 27 keeps only
    its low nibble and bit 5 before writing the new inversion bit. Thus vendor
    code clears byte 27 bits 6/7; encode_block_write then sets bit 7.
    """
    if len(raw) != 35:
        raise ValueError('Supply exactly 35 bytes from the original readback')
    params.validate('block')
    data = bytearray(raw)
    for offset, value in [(12, params.min_angle), (8, params.max_angle),
                          (10, params.neutral), (6, params.min_pulse_us), (2, params.max_pulse_us)]:
        data[offset:offset+2] = value.to_bytes(2, 'big')
    data[19] = ((params.deadband+2) << 4) | params.deadband
    data[14] = params.stall_time_ms // 100
    data[15] = (data[15] & 15) | (params.stall_power << 4)
    data[0], data[1] = params.gain, params.damping
    data[24] = (data[24] & 15) | (params.soft_start & 0xf0)
    data[28] = (data[28] & 15) | ((params.soft_start & 15) << 4)
    data[22] = params.max_power
    data[27] = (data[27] & 0x2f) | (params.inversion << 4)
    return bytes(data)


def encode_block_write(raw, params):
    payload = bytearray(patch_block_payload(raw, params))
    payload[27] |= 0x80
    frame = b'\x26\x40' + payload
    return frame + bytes([checksum(frame, correction=-1)])


def decode_block(frame):
    if len(frame) != 38 or frame[0] != 0x26:
        raise ValueError('Block frame: expected length 38 and leading 26')
    if checksum(frame[:-1], correction=-1) != frame[-1]:
        raise ValueError('Block frame: invalid sum-minus-one checksum')
    raw = bytes(frame[2:-1])
    return {'family': 'block', 'kind': 'parameter_block', 'second_byte': frame[1],
            'write_marker': bool(raw[27] & 0x80), 'raw_payload_hex': raw.hex(' '),
            'parameters': asdict(decode_block_payload(raw))}


def af_parameter_words(params):
    """v2.1.3 UI conversion, before its unchanged-field preservation quirks."""
    params.validate('af')
    return {
        0x01: (params.gain, 0), 0x05: (params.damping, 0),
        0x12: (params.stall_power*80, params.stall_time_ms),
        0x18: (params.max_power*80, 0),
        0x40: (0, params.min_angle), 0x41: (0, params.max_angle),
        0x42: (0, params.neutral), 0x43: (0, params.deadband),
        0x44: (0, params.inversion), 0x45: (0, params.soft_start),
        0x48: (params.min_pulse_us*4, params.max_pulse_us*4),
        # v2.1.3 sends zero here. Qt v1 exposes this field via its third checkbox.
        0x46: (0, 0),
    }


@dataclass(frozen=True)
class QtV1Parameters:
    """Qt 2024.08.30 profile. Power values here are unscaled raw words.

    This profile's 45=Lock Protect and 46=Soft Start enable MUST NOT be confused
    with v2.1.3's 45=numeric Soft Start and 46=zero.
    """
    min_angle_coefficient: int
    max_angle_coefficient: int
    neutral: int
    min_pulse_quarters: int
    max_pulse_quarters: int
    deadband: int
    gain: int
    damping: int
    max_power_raw: int
    stall_time_ms: int
    stall_power_raw: int
    inversion: int
    lock_protect: int
    soft_start_enabled: int


def af_qt_v1_parameter_words(params):
    p=params
    for name in ('min_angle_coefficient','max_angle_coefficient','deadband','gain','damping'):
        integer(getattr(p,name),255,name)
    for name in ('neutral','min_pulse_quarters','max_pulse_quarters','max_power_raw',
                 'stall_time_ms','stall_power_raw'):
        integer(getattr(p,name),65535,name)
    for name in ('inversion','lock_protect','soft_start_enabled'):
        integer(getattr(p,name),1,name)
    return {0x01:(p.gain,0),0x05:(p.damping,0),
        0x12:(p.stall_power_raw,p.stall_time_ms),0x18:(p.max_power_raw,0),
        0x40:(0,p.min_angle_coefficient),0x41:(0,p.max_angle_coefficient),
        0x42:(0,p.neutral),0x43:(0,p.deadband),0x44:(0,p.inversion),
        0x45:(0,p.lock_protect),0x48:(p.min_pulse_quarters,p.max_pulse_quarters),
        0x46:(0,p.soft_start_enabled)}


def decode_af_qt_v1_groups(groups):
    if set(groups)!=set(AF_READ_REGISTERS):
        raise ValueError('Supply exactly the eight AF read groups')
    if any(decode_af(value)['kind']!='response' for value in groups.values()):
        raise ValueError('An AF request/echo cannot be used as a servo response')
    words={key:(decode_af(value)['data0'],decode_af(value)['data1']) for key,value in groups.items()}
    return QtV1Parameters(words[0x51][0]&255,words[0x51][1]&255,words[0x52][0],
        words[0x50][0],words[0x50][1],words[0x53][0]&255,
        words[0x3d][0]&255,words[0x3d][1]&255,words[0x3f][0],
        words[0x38][1],words[0x38][0],groups[0x54][5],groups[0x54][4],groups[0x54][6])


def decode_af_groups(groups):
    """Decode 8 ordered replies. Replies carry no register ID or transaction ID.

    The caller must pair each reply with its one outstanding read request.
    Keep the original bytes as well as these displayed values.
    """
    if set(groups) != set(AF_READ_REGISTERS):
        raise ValueError('Supply exactly the eight AF read groups')
    if any(decode_af(value)['kind']!='response' for value in groups.values()):
        raise ValueError('An AF request/echo cannot be used as a servo response')
    words = {key: (decode_af(value)['data0'], decode_af(value)['data1']) for key, value in groups.items()}
    return ModernParameters(words[0x51][0], words[0x51][1], words[0x52][0],
        words[0x50][0]//4, words[0x50][1]//4, words[0x53][0], words[0x38][1],
        words[0x38][0]//80, words[0x3d][0], words[0x3d][1],
        groups[0x54][4], words[0x3f][0]//80, groups[0x54][5])


def decode_legacy(frame):
    if len(frame) != 20 or frame[0] != 0x55 or frame[-1] != 0xaa:
        raise ValueError('Legacy frame: expected 55 + 18 bytes + AA')
    if checksum(frame[1:18]) != frame[18]:
        raise ValueError('Legacy frame: invalid checksum')
    names = ('brake_coefficient', 'min_pulse', 'max_pulse', 'max_duty')
    data = dict(zip(names, struct.unpack_from('<4H', frame, 7)))
    data.update(torque_coefficient=frame[1], integral_coefficient=frame[2],
        direction=frame[3]&1, left_angle_coefficient=frame[4], sensitivity=frame[5],
        integral_speed=frame[6], right_angle_coefficient=frame[15],
        middle_position=int.from_bytes(frame[16:18], 'little'),
        lock_protect=(frame[3]>>4)&1, soft_start=(frame[3]>>5)&1)
    return {'family': 'legacy', 'flags': frame[3], 'parameters': data,
        'write_request_bit': bool(frame[3]&2), 'write_ack_bit': bool(frame[3]&4),
        'read_ack_bit': bool(frame[3]&8), 'unknown_flag_bits': frame[3]&0xc0}


def encode_legacy(params, write=False):
    p = params
    byte_names = ('torque_coefficient', 'integral_coefficient', 'left_angle_coefficient',
                  'sensitivity', 'integral_speed', 'right_angle_coefficient')
    word_names = ('brake_coefficient', 'min_pulse', 'max_pulse', 'max_duty', 'middle_position')
    for name in byte_names + word_names + ('direction', 'lock_protect', 'soft_start'):
        integer(p[name], 255 if name in byte_names else 65535 if name in word_names else 1, name)
    flags = p['direction'] | (int(bool(write))<<1) | (p['lock_protect']<<4) | (p['soft_start']<<5)
    frame = bytes([0x55,p['torque_coefficient'],p['integral_coefficient'],flags,
                   p['left_angle_coefficient'],p['sensitivity'],p['integral_speed']])
    frame += struct.pack('<4H', *(p[name] for name in word_names[:4]))
    frame += bytes([p['right_angle_coefficient']]) + struct.pack('<H',p['middle_position'])
    return frame + bytes([checksum(frame,1),0xaa])


def decode_info(frame):
    if len(frame) != 14 or frame[0] != 0x8f or checksum(frame[:-1]) != frame[-1]:
        raise ValueError('Info frame: expected 14 bytes, header 8F, additive checksum')
    return {'family': 'info', 'version_raw': frame[1:3].hex(' '),
            'parameter_checksum': int.from_bytes(frame[3:5], 'big'),
            'program_checksum': int.from_bytes(frame[5:9], 'big'),
            'program_crc': int.from_bytes(frame[9:13], 'big')}


def decode(frame):
    if frame == BLOCK_READ_REQUEST:
        return {'family': 'block', 'kind': 'read_request'}
    if frame == BLOCK_WRITE_ACK:
        return {'family': 'block', 'kind': 'write_ack'}
    if frame[:2] == b'\xaf\xfa':
        return decode_af(frame)
    if frame[:1] == b'\x55':
        return decode_legacy(frame)
    if frame[:1] == b'\x26':
        return decode_block(frame)
    if frame[:1] == b'\x8f':
        return decode_info(frame)
    raise ValueError('Unknown frame family')


class StreamDecoder:
    """Bounded passive decoder for noisy/fragmented byte logs; never sends data.

    TX echoes remain labelled as requests. This parser deliberately validates
    more strictly than the vendor GUI (including AF FA); it is not a clone of
    the GUI's failure modes and does not infer a physical sender from bytes.
    """
    def __init__(self):
        self.buffer = bytearray()
        self.dropped_bytes = 0

    def feed(self, chunk):
        output = []
        for value in chunk:
            self.buffer.append(value)
            while self.buffer:
                first = self.buffer[0]
                if first == 0xaf:
                    if len(self.buffer) < 4:
                        break
                    count = int.from_bytes(self.buffer[2:4], 'big')
                    if self.buffer[1] != 0xfa or count not in (9,10):
                        count = 0
                else:
                    count = {0x55:20,0x26:38,0x81:4,0x80:4,0x8f:14}.get(first,0)
                if count and len(self.buffer) < count:
                    break
                if count:
                    frame = bytes(self.buffer[:count])
                    try:
                        item = decode(frame)
                    except ValueError:
                        pass
                    else:
                        output.append({'hex': frame.hex(' '), **item})
                        del self.buffer[:count]
                        continue
                del self.buffer[0]
                self.dropped_bytes += 1
        return output


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    commands = cli.add_subparsers(dest='command', required=True)
    parse = commands.add_parser('decode', help='Decode one frame from hexadecimal text')
    parse.add_argument('hex')
    stream = commands.add_parser('stream', help='Decode a saved byte log (no serial access)')
    stream.add_argument('file', type=Path)
    stream.add_argument('--hex-text', action='store_true', help='File is whitespace-separated hex, not binary')
    commands.add_parser('read-requests', help='Print read request bytes only; sends nothing')
    args = cli.parse_args()
    if args.command == 'decode':
        result = decode(bytes.fromhex(args.hex))
    elif args.command == 'stream':
        data = bytes.fromhex(args.file.read_text(encoding='utf-8')) if args.hex_text else args.file.read_bytes()
        parser = StreamDecoder()
        result = {'frames': parser.feed(data), 'dropped_bytes': parser.dropped_bytes,
                  'remaining_hex': parser.buffer.hex(' ')}
    else:
        result = {'block': BLOCK_READ_REQUEST.hex(' '),
                  'af': {f'{r:02x}': encode_af_request(r).hex(' ') for r in AF_READ_REGISTERS},
                  'hardware_io': False}
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
