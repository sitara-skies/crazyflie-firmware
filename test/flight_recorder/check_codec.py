"""Checks the flight recorder codec: decodes codec_test's frames with the
reference decoder (tools/sitara/flightrec.py) and compares every sample.

    ./codec_test 100 3000 > out.txt && python3 test/flight_recorder/check_codec.py out.txt

Also checks that losing frames only loses the samples up to the next key frame,
and prints the packing ratio. Exits non-zero on any mismatch.
"""

from __future__ import annotations

import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "tools", "sitara"))
import flightrec  # noqa: E402

BATTERY_TOLERANCE_MV = 5
ANGLE_TOLERANCE_CDEG = 10  # half a 0.2-degree delta unit


def load(path):
    truth, frames = [], {}
    with open(path) as fh:
        for line in fh:
            kind, rest = line.split(" ", 1)
            if kind == "S":
                truth.append([int(v) for v in rest.split()])
            elif kind == "F":
                raw = bytes.fromhex(rest.strip())
                assert len(raw) == flightrec.FRAME_SIZE
                frames[len(frames)] = raw
    return truth, frames


def compare(sample, t, last_key):
    i, px, py, pz, sx, sy, sz, roll, pitch, yaw, m1, m2, m3, m4, vbat, state, sup = t
    errs = []
    if sample.index != i:
        errs.append(f"index {sample.index} != {i}")
    if sample.pos_mm != (px, py, pz):
        errs.append(f"pos {sample.pos_mm} != {(px, py, pz)}")
    if sample.setpoint_mm != (sx, sy, sz):
        errs.append(f"setpoint {sample.setpoint_mm} != {(sx, sy, sz)}")
    if abs(sample.roll_cdeg - roll) > ANGLE_TOLERANCE_CDEG or abs(sample.pitch_cdeg - pitch) > ANGLE_TOLERANCE_CDEG:
        errs.append(f"attitude {(sample.roll_cdeg, sample.pitch_cdeg)} vs {(roll, pitch)}")
    mean = round((m1 + m2 + m3 + m4) / 4 + 1e-9)
    if sample.key:
        if sample.motors != (m1, m2, m3, m4):
            errs.append(f"motors {sample.motors} != {(m1, m2, m3, m4)}")
        if sample.yaw_ddeg != yaw or sample.show_state != state or sample.supervisor != sup:
            errs.append("key fields differ")
        if abs(sample.vbat_mv - vbat) > BATTERY_TOLERANCE_MV:
            errs.append(f"battery {sample.vbat_mv} vs {vbat}")
    else:
        if abs(sample.motor_mean - mean) > 1:
            errs.append(f"motor mean {sample.motor_mean} vs {mean}")
        # carried over from the last key frame: yaw within the 1-degree key threshold, state and flags equal
        if abs(sample.yaw_ddeg - yaw) > 10 or sample.show_state != state or sample.supervisor != sup:
            errs.append(f"carried fields {(sample.yaw_ddeg, sample.show_state, sample.supervisor)} vs {(yaw, state, sup)}")
    return errs


def main(path):
    truth, frames = load(path)
    samples, report = flightrec.decode_frames(frames)
    failures = 0
    if len(samples) != len(truth):
        print(f"FAIL: decoded {len(samples)} samples, recorded {len(truth)}")
        failures += 1
    for s in samples:
        errs = compare(s, truth[s.index], None)
        if errs:
            failures += 1
            if failures <= 10:
                print(f"FAIL sample {s.index}: {'; '.join(errs)}")
    keys = sum(1 for s in samples if s.key)
    print(f"{len(truth)} samples in {len(frames)} frames ({len(truth) / len(frames):.2f} samples per frame, "
          f"{keys} key samples); report {report.missing_frames[:5]} lost {report.lost_samples}")

    # Lose 5% of frames at random: samples after each gap are lost up to the next key frame, never wrong.
    rng = random.Random(7)
    kept = {n: f for n, f in frames.items() if rng.random() > 0.05}
    lossy, lreport = flightrec.decode_frames(kept)
    wrong = sum(1 for s in lossy if compare(s, truth[s.index], None))
    print(f"with {len(frames) - len(kept)} of {len(frames)} frames dropped: {len(lossy)} samples decoded, "
          f"{lreport.lost_samples} unrecoverable without the ring, {wrong} wrong")
    if wrong:
        print("FAIL: frames lost in transit produced wrong samples")
        failures += 1
    if len(lossy) + lreport.lost_samples > len(truth):
        print("FAIL: more samples than recorded")
        failures += 1

    print("PASS" if failures == 0 else f"FAIL ({failures})")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
