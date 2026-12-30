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
 * The recorder samples the drone's state every flightrec.period ms (10-1000;
 * 0, the default, picks 100 ms when streaming and 500 ms when not) from
 * takeoff until shortly after landing, packs the samples into
 * 30-byte frames (flight_recorder_codec.h) and keeps the frames in a ring
 * buffer in RAM.
 *
 * With flightrec.stream = 1 it also sends each frame once over the radio, on
 * the app channel (CRTP port 13, channel 2), as the link allows: at most a few
 * frames wait in the radio queue at a time, so replies to the ground are never
 * stuck behind the stream. Frames the radio has not taken yet stay in the ring;
 * if the ring wraps before they are sent, they are counted in framesDropped.
 * Switched on during a recording, the stream starts from the oldest frame the
 * ring holds; switched on between recordings, it sends nothing until the next
 * one starts. Frames carry no session number, so the ground tells recordings
 * apart by watching flightrec.session.
 *
 * The ground fills frames lost in the air, and downloads after landing, by
 * reading the ring through the memory subsystem (type MEM_TYPE_FLIGHT_RECORDER).
 * The recording lives in RAM only: it survives landing but not a reboot or a
 * power-off. The next takeoff starts a new recording and replaces it.
 *
 * The ring holds 819 frames. A frame carries 1.93 samples on average with a
 * key frame every 100 samples and 1.65 with one every 10 (codec test), so the
 * ring holds about 16 s at 10 ms, 2.2 min at 100 ms and 11 min at 500 ms.
 * Unlike version 1 it never thins out old samples: a recording that is not
 * streamed keeps only its last 1,350-1,600 samples, which is why the automatic
 * period is 500 ms when the stream is off.
 *
 * Layout of the memory, little-endian:
 *   offset 0:  flight_recorder_header_t (32 bytes)
 *   offset 32: the ring, capacity frames of FR_FRAME_SIZE (30) bytes. Frame
 *              number n (counting from 0 in this recording) is in slot
 *              n % capacity, and its bytes 1-2 hold n % 65536. The frames
 *              still held are max(0, framesWritten - capacity) up to
 *              framesWritten - 1.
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
#define FLIGHT_RECORDER_VERSION 2

typedef enum {
  FLIGHT_RECORDER_EMPTY = 0,     /* nothing recorded since boot */
  FLIGHT_RECORDER_RECORDING = 1, /* recording now */
  FLIGHT_RECORDER_COMPLETE = 2,  /* last flight recorded, landed */
} flight_recorder_status_t;

/** Bits of flight_recorder_header_t.flags */
#define FLIGHT_RECORDER_FLAG_WRAPPED 0x01      /* the ring has wrapped: the oldest frames are gone */
#define FLIGHT_RECORDER_FLAG_NO_SHOW_CLOCK 0x02 /* no show start time when recording began */
#define FLIGHT_RECORDER_FLAG_FORCED 0x04       /* started by flightrec.force, not by a takeoff */

/* Every field sits on its natural boundary, so the log subsystem can read them. */
typedef struct __attribute__((packed)) {
  char magic[4];          /*  0: "SSFR" */
  uint8_t version;        /*  4: FLIGHT_RECORDER_VERSION */
  uint8_t frameSize;      /*  5: FR_FRAME_SIZE */
  uint16_t capacity;      /*  6: number of frames the ring holds */
  uint32_t framesWritten; /*  8: frames written in this recording */
  uint32_t framesDropped; /* 12: frames the ring overwrote before the stream could send them */
  int32_t showMsAtStart;  /* 16: show clock (ms since show start) when recording began; INT32_MIN if none */
  uint32_t bootMsAtStart; /* 20: ms since boot when recording began; sample i was taken i * periodMs later */
  uint16_t periodMs;      /* 24: time between samples, ms */
  uint16_t keyEvery;      /* 26: a key frame at least every this many samples */
  uint16_t session;       /* 28: increments with every new recording since boot */
  uint8_t status;         /* 30: flight_recorder_status_t */
  uint8_t flags;          /* 31: FLIGHT_RECORDER_FLAG_* */
} flight_recorder_header_t;

void flightRecorderInit(void);
bool flightRecorderTest(void);

/**
 * Runs the recorder; never returns. Call it from a task that has nothing else
 * to do (the drone show app task).
 */
void flightRecorderRun(void);

#endif // __SITARA_FLIGHT_RECORDER_H__
