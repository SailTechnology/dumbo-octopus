"""Frozen recording wire format; identity is checked again by the archive writer."""
import re

BINARY_PAGE_MAX = 512
ROW_BYTES = {'imu': 96, 'eye': 64, 'depth': 32}


def decode_binary_page(body, identity):
    fields = (identity or '').split(',')
    if (len(fields) != 7 or fields[0] != '1' or
            not re.fullmatch('[0-9a-f]{12}', fields[1]) or fields[4] not in ROW_BYTES or
            any(not re.fullmatch('[0-9]{1,10}', fields[i]) for i in (2, 3, 5, 6))):
        raise ValueError('板载二进制分页身份头无效')
    boot, session, offset, count = (int(fields[i]) for i in (2, 3, 5, 6))
    if (not 0 < boot <= 0xffffffff or not 0 < session <= 0xffffffff or
            not 0 <= offset <= 262144 or not 1 <= count <= BINARY_PAGE_MAX or
            len(body) != count * ROW_BYTES[fields[4]]):
        raise ValueError('板载二进制分页长度或范围不符')
    return dict(device_id=fields[1], boot_id=boot, session_id=session, part=fields[4],
                offset=offset, count=count, data=body)
