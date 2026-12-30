/*
 * Feeds a synthetic flight through the flight recorder codec and prints each
 * sample ("S ...") and each finished frame ("F <hex>") for check_codec.py,
 * which decodes the frames with tools/sitara/flightrec.py and compares.
 *
 *   cc -std=c11 -Wall -Wextra -Werror -I app/interface \
 *      app/src/flight_recorder_codec.c test/flight_recorder/codec_test.c -o codec_test -lm
 *   ./codec_test 100 3000 > out.txt   # keyEvery, samples
 *
 * Copyright 2026 Sitara Systems. GPL-3.0-or-later, like the firmware.
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "flight_recorder_codec.h"

static uint32_t frameNumber = 0;

static void emit(const uint8_t* f) {
  uint8_t copy[FR_FRAME_SIZE];
  for (int i = 0; i < FR_FRAME_SIZE; i++) {
    copy[i] = f[i];
  }
  /* As storeFrame() does in flight_recorder.c */
  copy[1] = (uint8_t) (frameNumber & 0xFF);
  copy[2] = (uint8_t) ((frameNumber >> 8) & 0xFF);
  frameNumber++;
  printf("F ");
  for (int i = 0; i < FR_FRAME_SIZE; i++) {
    printf("%02x", copy[i]);
  }
  printf("\n");
}

static int16_t clamp16(double v) {
  if (v > 32767) return 32767;
  if (v < -32768) return -32768;
  return (int16_t) lround(v);
}

int main(int argc, char** argv) {
  int keyEvery = argc > 1 ? atoi(argv[1]) : 100;
  int count = argc > 2 ? atoi(argv[2]) : 3000;
  fr_codec_t codec;
  frCodecReset(&codec, (uint16_t) keyEvery);
  srand(12345);

  for (int i = 0; i < count; i++) {
    double t = i * 0.01;
    fr_sample_t s;
    /* Smooth orbit, with a fast dash (over 127 mm per sample) from 8 to 9 s */
    double speed = (t > 8.0 && t < 9.0) ? 15.0 : 1.0;
    s.pos[0] = clamp16(1500.0 * sin(0.7 * t * speed));
    s.pos[1] = clamp16(1200.0 * cos(0.5 * t) + (rand() % 7 - 3));
    s.pos[2] = clamp16(1000.0 + 400.0 * sin(0.3 * t));
    s.setpoint[0] = clamp16(1500.0 * sin(0.7 * t * speed));
    s.setpoint[1] = clamp16(1200.0 * cos(0.5 * t));
    s.setpoint[2] = clamp16(1000.0 + 400.0 * sin(0.3 * t));
    /* Attitude with noise, and a 20-degree jolt at 12 s */
    double jolt = (i == 1200) ? 2000.0 : 0.0;
    s.roll = clamp16(800.0 * sin(2.0 * t) + (rand() % 41 - 20) + jolt);
    s.pitch = clamp16(-600.0 * cos(1.7 * t) + (rand() % 41 - 20));
    /* Slow turn, with a 90 deg/s spin from 20 to 24 s, wrapping at 180 degrees */
    double yawDeg = 0.3 * t + (t > 20.0 ? 90.0 * (fmin(t, 24.0) - 20.0) : 0.0) + 100.0;
    s.yaw = clamp16(10.0 * (fmod(yawDeg + 180.0, 360.0) - 180.0));
    for (int m = 0; m < 4; m++) {
      s.motor[m] = (uint8_t) (150 + 40 * sin(t + m) + (rand() % 5));
    }
    s.vbatMv = (uint16_t) (4150 - i / 10);
    s.showState = (uint8_t) (i < 150 ? 5 : (i < count - 150 ? 6 : 7));
    s.supervisor = (uint8_t) ((i == 2000) ? 0x3a : 0x1a);

    printf("S %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d\n", i,
           s.pos[0], s.pos[1], s.pos[2], s.setpoint[0], s.setpoint[1], s.setpoint[2],
           s.roll, s.pitch, s.yaw, s.motor[0], s.motor[1], s.motor[2], s.motor[3],
           s.vbatMv, s.showState, s.supervisor);

    uint8_t out[2][FR_FRAME_SIZE];
    int n = frCodecAdd(&codec, &s, out);
    for (int k = 0; k < n; k++) {
      emit(out[k]);
    }
  }
  uint8_t last[FR_FRAME_SIZE];
  if (frCodecFlush(&codec, last)) {
    emit(last);
  }
  return 0;
}
