/*
 * Onboard flight recorder for Sitara Skies shows.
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

/**
 * The recorder samples the drone's state at 10 Hz into RAM from takeoff
 * until shortly after landing, and exposes the recording in the memory
 * subsystem (type MEM_TYPE_FLIGHT_RECORDER) so the ground can download it
 * over the radio after the flight.
 *
 * The recording lives in RAM only: it survives landing but not a reboot or a
 * power-off. The next takeoff starts a new recording and replaces it.
 *
 * Layout of the memory, little-endian:
 *
 *   offset 0:  flight_recorder_header_t (32 bytes)
 *   offset 32: header.count samples of flight_recorder_sample_t (28 bytes)
 *
 * When the buffer fills up, the recorder keeps every second sample and halves
 * its rate, so a longer flight is still recorded from start to end, at a
 * lower rate. header.period_ms gives the rate in force.
 */

#ifndef __SITARA_FLIGHT_RECORDER_H__
#define __SITARA_FLIGHT_RECORDER_H__

#include <stdbool.h>
#include <stdint.h>

#include "mem.h"

/**
 * Memory type of the flight recorder in the memory subsystem. Upstream types
 * stop at 0x21 and the safety fence uses 0x40, see fence.c.
 */
#define MEM_TYPE_FLIGHT_RECORDER ((MemoryType_t) 0x41)

#define FLIGHT_RECORDER_MAGIC "SSFR"
#define FLIGHT_RECORDER_VERSION 1

typedef enum {
  FLIGHT_RECORDER_EMPTY = 0,     /* nothing recorded since boot */
  FLIGHT_RECORDER_RECORDING = 1, /* recording now */
  FLIGHT_RECORDER_COMPLETE = 2,  /* last flight recorded, landed */
} flight_recorder_status_t;

/** Bits of flight_recorder_header_t.flags */
#define FLIGHT_RECORDER_FLAG_DECIMATED 0x01 /* buffer filled up, rate halved at least once */
#define FLIGHT_RECORDER_FLAG_NO_SHOW_CLOCK 0x02 /* no show start time when recording began */

typedef struct __attribute__((packed)) {
  char magic[4];          /* "SSFR" */
  uint8_t version;        /* FLIGHT_RECORDER_VERSION */
  uint8_t sampleSize;     /* sizeof(flight_recorder_sample_t) */
  uint16_t capacity;      /* number of samples the buffer holds */
  uint16_t count;         /* number of samples recorded */
  uint16_t periodMs;      /* time between samples, ms */
  uint8_t status;         /* flight_recorder_status_t */
  uint8_t flags;          /* FLIGHT_RECORDER_FLAG_* */
  uint16_t session;       /* increments with every new recording since boot */
  int32_t showMsAtStart;  /* show clock (ms since show start) when recording began; INT32_MIN if none */
  uint32_t bootMsAtStart; /* ms since boot when recording began */
  uint8_t reserved[8];
} flight_recorder_header_t;

typedef struct __attribute__((packed)) {
  uint16_t t10ms;         /* time since recording began, 10 ms units; wraps after 655 s */
  int16_t pos[3];         /* position estimate x, y, z, mm */
  int16_t setpoint[3];    /* position setpoint x, y, z, mm */
  int16_t roll;           /* attitude estimate, centidegrees */
  int16_t pitch;          /* centidegrees */
  int16_t yaw;            /* decidegrees */
  uint8_t motor[4];       /* motor outputs m1..m4, 0-255 (PWM / 256) */
  uint16_t vbatMv;        /* battery voltage, mV */
  uint8_t showState;      /* show_state_t from drone_show.h */
  uint8_t supervisor;     /* low byte of supervisor.info: armed, flying, tumbled, locked, crashed... */
} flight_recorder_sample_t;

void flightRecorderInit(void);
bool flightRecorderTest(void);

/**
 * Runs the recorder; never returns. Call it from a task that has nothing else
 * to do (the drone show app task).
 */
void flightRecorderRun(void);

#endif // __SITARA_FLIGHT_RECORDER_H__
