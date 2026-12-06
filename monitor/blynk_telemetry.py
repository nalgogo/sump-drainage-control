"""Atomic Blynk String frame: [version, PC reception Unix time, original CSV]."""
import json
import math


def encode_frame(line, received_unix):
    if len(line.split(',')) not in (12, 17, 20) or not math.isfinite(received_unix):
        raise ValueError('invalid source sample')
    frame = json.dumps([1, round(received_unix, 3), line], separators=(',', ':'), allow_nan=False)
    if len(frame.encode('utf-8')) > 900:
        raise ValueError('telemetry frame is too large')
    return frame


def decode_frame(value):
    if isinstance(value, list):
        if len(value) != 1:
            raise ValueError('one String value required')
        value = value[0]
    if not isinstance(value, str) or len(value) > 1024:
        raise ValueError('String telemetry required')
    frame = json.loads(value)
    if (not isinstance(frame, list) or len(frame) != 3 or frame[0] != 1
            or not isinstance(frame[2], str)):
        raise ValueError('unsupported telemetry frame')
    at = float(frame[1])
    if not math.isfinite(at):
        raise ValueError('invalid source time')
    return {'line': frame[2], 'received_at': at}
