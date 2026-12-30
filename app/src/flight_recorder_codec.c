/*
 * Packed sample frames of the Sitara flight recorder. See
 * flight_recorder_codec.h for the format.
 *
 * Copyright 2026 Sitara Systems.
 *
 * This app is free software: you can redistribute it and/or modify it under
 * the terms of the GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option) any later
 * version.
 *
 * This app is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along with
 * this program. If not, see <https://www.gnu.org/licenses/>.
 */

#include <string.h>

#include "flight_recorder_codec.h"

static void putU16(uint8_t* p, uint16_t v) {
  p[0] = (uint8_t) (v & 0xFF);
  p[1] = (uint8_t) (v >> 8);
}

static void putI16(uint8_t* p, int16_t v) {
  putU16(p, (uint16_t) v);
}

static uint8_t frameHead(int type, int count, uint32_t firstIndex) {
  return (uint8_t) (((type & 0x03) << 6) | (((count - 1) & 0x03) << 4) | (firstIndex & 0x0F));
}

static uint8_t batteryByte(uint16_t vbatMv) {
  if (vbatMv <= 2500) {
    return 0;
  }
  uint32_t v = (vbatMv - 2500u + 5u) / 10u;
  return v > 255 ? 255 : (uint8_t) v;
}

static uint8_t motorMean(const fr_sample_t* s) {
  return (uint8_t) (((unsigned) s->motor[0] + s->motor[1] + s->motor[2] + s->motor[3] + 2u) / 4u);
}

static bool fitsInt8(int32_t v) {
  return v >= -128 && v <= 127;
}

/** Rounds a / b to the nearest integer, halves away from zero. */
static int32_t roundDiv(int32_t a, int32_t b) {
  return a >= 0 ? (a + b / 2) / b : -((-a + b / 2) / b);
}

void frCodecReset(fr_codec_t* codec, uint16_t keyEvery) {
  memset(codec, 0, sizeof(*codec));
  codec->keyEvery = keyEvery > 0 ? keyEvery : 1;
}

int frCodecFlush(fr_codec_t* codec, uint8_t out[FR_FRAME_SIZE]) {
  if (codec->pendingCount == 0) {
    return 0;
  }
  uint32_t first = codec->nextIndex - codec->pendingCount;
  codec->pending[0] = frameHead(FR_FRAME_DELTA, codec->pendingCount, first);
  memcpy(out, codec->pending, FR_FRAME_SIZE);
  memset(codec->pending, 0, sizeof(codec->pending));
  codec->pendingCount = 0;
  return 1;
}

static void writeKey(fr_codec_t* codec, const fr_sample_t* s, uint8_t* f) {
  memset(f, 0, FR_FRAME_SIZE);
  f[0] = frameHead(FR_FRAME_KEY, 1, codec->nextIndex);
  uint8_t* p = f + 3;
  putU16(p, (uint16_t) codec->nextIndex); p += 2;
  for (int i = 0; i < 3; i++) { putI16(p, s->pos[i]); p += 2; }
  for (int i = 0; i < 3; i++) { putI16(p, s->setpoint[i]); p += 2; }
  putI16(p, s->roll); p += 2;
  putI16(p, s->pitch); p += 2;
  putI16(p, s->yaw); p += 2;
  for (int i = 0; i < 4; i++) { *p++ = s->motor[i]; }
  *p++ = batteryByte(s->vbatMv);
  *p++ = s->showState;
  *p++ = s->supervisor;

  for (int i = 0; i < 3; i++) {
    codec->pos[i] = s->pos[i];
    codec->setpoint[i] = s->setpoint[i];
  }
  codec->roll = s->roll;
  codec->pitch = s->pitch;
  codec->keyYaw = s->yaw;
  codec->keyShowState = s->showState;
  codec->keySupervisor = s->supervisor;
  codec->lastKeyIndex = codec->nextIndex;
  codec->hasKey = true;
}

int frCodecAdd(fr_codec_t* codec, const fr_sample_t* s, uint8_t out[2][FR_FRAME_SIZE]) {
  int n = 0;

  int32_t dpos[3] = {0, 0, 0}, dsp[3] = {0, 0, 0};
  bool needKey = !codec->hasKey
    || codec->nextIndex - codec->lastKeyIndex >= (uint32_t) codec->keyEvery
    || s->showState != codec->keyShowState
    || s->supervisor != codec->keySupervisor;

  int32_t dyaw = (int32_t) s->yaw - codec->keyYaw;
  if (dyaw > FR_YAW_KEY_THRESHOLD_DDEG || dyaw < -FR_YAW_KEY_THRESHOLD_DDEG) {
    needKey = true;
  }

  for (int i = 0; i < 3 && !needKey; i++) {
    dpos[i] = (int32_t) s->pos[i] - codec->pos[i];
    dsp[i] = (int32_t) s->setpoint[i] - codec->setpoint[i];
    if (!fitsInt8(dpos[i]) || !fitsInt8(dsp[i])) {
      needKey = true;
    }
  }

  int32_t droll = 0, dpitch = 0;
  if (!needKey) {
    droll = roundDiv((int32_t) s->roll - codec->roll, FR_ANGLE_DELTA_UNIT_CDEG);
    dpitch = roundDiv((int32_t) s->pitch - codec->pitch, FR_ANGLE_DELTA_UNIT_CDEG);
    if (!fitsInt8(droll) || !fitsInt8(dpitch)) {
      needKey = true;
    }
  }

  if (needKey) {
    n += frCodecFlush(codec, out[n]);
    writeKey(codec, s, out[n]);
    n++;
    codec->nextIndex++;
    return n;
  }

  uint8_t* p = codec->pending + 3 + codec->pendingCount * FR_DELTA_SAMPLE_SIZE;
  for (int i = 0; i < 3; i++) { *p++ = (uint8_t) (int8_t) dpos[i]; }
  for (int i = 0; i < 3; i++) { *p++ = (uint8_t) (int8_t) dsp[i]; }
  *p++ = (uint8_t) (int8_t) droll;
  *p++ = (uint8_t) (int8_t) dpitch;
  *p++ = motorMean(s);

  for (int i = 0; i < 3; i++) {
    codec->pos[i] = (int16_t) (codec->pos[i] + dpos[i]);
    codec->setpoint[i] = (int16_t) (codec->setpoint[i] + dsp[i]);
  }
  codec->roll = (int16_t) (codec->roll + droll * FR_ANGLE_DELTA_UNIT_CDEG);
  codec->pitch = (int16_t) (codec->pitch + dpitch * FR_ANGLE_DELTA_UNIT_CDEG);
  codec->pendingCount++;
  codec->nextIndex++;

  if (codec->pendingCount == FR_DELTA_MAX_SAMPLES) {
    n += frCodecFlush(codec, out[n]);
  }
  return n;
}
