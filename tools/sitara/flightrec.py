"""Decoder for the Sitara flight recorder, version 2 (packed frames).

The format is defined in app/interface/flight_recorder_codec.h (frames) and
app/interface/flight_recorder.h (the memory header and ring). This module is
the reference decoder: the CI codec test checks the firmware encoder against
it, and the ground tools import it.

    from flightrec import Header, decode_frames

    header = Header.parse(raw[:32])
    samples, report = decode_frames(frames_by_number, header)
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, field

FRAME_SIZE = 30
FRAME_KEY = 0
FRAME_DELTA = 1
DELTA_SAMPLE = struct.Struct("<3b3b2bB")  # 9 bytes
KEY_PAYLOAD = struct.Struct("<H3h3h3h4BBBB")  # 27 bytes
HEADER = struct.Struct("<4sBBHIIiIHHHBB")  # 32 bytes
ANGLE_DELTA_UNIT_CDEG = 20
assert DELTA_SAMPLE.size == 9 and KEY_PAYLOAD.size == 27 and HEADER.size == 32

STATUS = {0: "empty", 1: "recording", 2: "complete"}
FLAG_WRAPPED, FLAG_NO_SHOW_CLOCK, FLAG_FORCED = 0x01, 0x02, 0x04


@dataclass
class Header:
    magic: bytes
    version: int
    frame_size: int
    capacity: int
    frames_written: int
    frames_dropped: int
    show_ms_at_start: int | None
    boot_ms_at_start: int
    period_ms: int
    key_every: int
    session: int
    status: int
    flags: int

    @classmethod
    def parse(cls, raw: bytes) -> "Header":
        (magic, version, frame_size, capacity, written, dropped, show_ms, boot_ms,
         period_ms, key_every, session, status, flags) = HEADER.unpack(raw[:32])
        return cls(magic, version, frame_size, capacity, written, dropped,
                   None if show_ms == -2**31 else show_ms, boot_ms, period_ms,
                   key_every, session, status, flags)

    @property
    def oldest_frame(self) -> int:
        """Oldest frame number the ring still holds."""
        return max(0, self.frames_written - self.capacity)


@dataclass
class Sample:
    index: int
    pos_mm: tuple[int, int, int]
    setpoint_mm: tuple[int, int, int]
    roll_cdeg: int
    pitch_cdeg: int
    yaw_ddeg: int
    motors: tuple[int, ...]  # four motors in key samples, their mean (one value) in delta samples
    vbat_mv: int
    show_state: int
    supervisor: int
    key: bool

    @property
    def motor_mean(self) -> int:
        return round(sum(self.motors) / len(self.motors)) if len(self.motors) > 1 else self.motors[0]


@dataclass
class Report:
    frames: int = 0
    missing_frames: list[int] = field(default_factory=list)
    lost_samples: int = 0   # samples in delta frames that could not be rebuilt (no key frame before them)
    gaps: list[tuple[int, int]] = field(default_factory=list)  # (first, last) sample index ranges never seen


def frame_number(frame: bytes) -> int:
    """Frame number modulo 65536, from bytes 1-2."""
    return frame[1] | (frame[2] << 8)


def frame_kind(frame: bytes) -> tuple[int, int, int]:
    """(type, number of samples, first sample index modulo 16)."""
    return frame[0] >> 6, ((frame[0] >> 4) & 0x03) + 1, frame[0] & 0x0F


def _unwrap16(value: int, near: int) -> int:
    """The integer congruent to value mod 65536 that is closest to near."""
    base = near - (near % 65536)
    best = min((base - 65536 + value, base + value, base + 65536 + value), key=lambda v: abs(v - near))
    return best


def decode_frames(frames: dict[int, bytes], header: Header | None = None) -> tuple[list[Sample], Report]:
    """Decode frames keyed by full frame number, in order.

    Frames missing from the dict break the delta chain: the delta frames after
    a gap cannot be rebuilt until the next key frame, so fill gaps from the
    ring before decoding. Their samples are counted in report.lost_samples.
    """
    report = Report()
    samples: list[Sample] = []
    if not frames:
        return samples, report
    numbers = sorted(frames)
    expected = numbers[0]
    last_index: int | None = None
    have_chain = False
    recon = None  # [pos(3), sp(3), roll, pitch]
    key_fields = None  # (yaw, vbat, state, supervisor)

    for n in numbers:
        if n != expected:
            report.missing_frames.extend(range(expected, n))
            have_chain = False
        expected = n + 1
        f = frames[n]
        report.frames += 1
        ftype, count, first_low = frame_kind(f)

        if ftype == FRAME_KEY:
            (idx16, px, py, pz, sx, sy, sz, roll, pitch, yaw, m1, m2, m3, m4, vb, state, sup) = \
                KEY_PAYLOAD.unpack(f[3:30])
            index = idx16 if last_index is None else _unwrap16(idx16, last_index + 1)
            vbat = 2500 + vb * 10 if vb else 0
            recon = [px, py, pz, sx, sy, sz, roll, pitch]
            key_fields = (yaw, vbat, state, sup)
            have_chain = True
            s = Sample(index, (px, py, pz), (sx, sy, sz), roll, pitch, yaw, (m1, m2, m3, m4), vbat, state, sup, True)
            if last_index is not None and index > last_index + 1:
                report.gaps.append((last_index + 1, index - 1))
            samples.append(s)
            last_index = index
            continue

        if ftype != FRAME_DELTA:
            raise ValueError(f"frame {n}: unknown type {ftype}")

        # Index of the first sample: the one after the last we saw, moved on to
        # match the low four bits if samples went missing in between.
        predicted = 0 if last_index is None else last_index + 1
        first = predicted + ((first_low - predicted) % 16)
        if not have_chain:
            report.lost_samples += count
            last_index = first + count - 1
            continue
        if first != predicted:
            have_chain = False
            report.lost_samples += count
            last_index = first + count - 1
            continue
        for k in range(count):
            dx, dy, dz, ex, ey, ez, dr, dp, mm = DELTA_SAMPLE.unpack_from(f, 3 + 9 * k)
            for i, d in enumerate((dx, dy, dz, ex, ey, ez)):
                recon[i] += d
            recon[6] += dr * ANGLE_DELTA_UNIT_CDEG
            recon[7] += dp * ANGLE_DELTA_UNIT_CDEG
            yaw, vbat, state, sup = key_fields
            samples.append(Sample(first + k, tuple(recon[0:3]), tuple(recon[3:6]), recon[6], recon[7],
                                  yaw, (mm,), vbat, state, sup, False))
        last_index = first + count - 1

    return samples, report
