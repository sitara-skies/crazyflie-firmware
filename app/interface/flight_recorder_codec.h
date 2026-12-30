/*
 * Packed sample frames of the Sitara flight recorder.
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
 * The codec packs recorder samples into 30-byte frames, the payload of one
 * radio packet (CRTP_MAX_DATA_SIZE and APPCHANNEL_MTU are both 30). It has no
 * FreeRTOS or firmware dependencies, so it also builds on a PC for tests
 * (test/flight_recorder/).
 *
 * Every frame, little-endian:
 *
 *   byte 0     bits 7-6  frame type: 0 = key frame, 1 = delta frame
 *              bits 5-4  number of samples in the frame, minus one (0-2)
 *              bits 3-0  index of the frame's first sample, modulo 16
 *   bytes 1-2  frame sequence number, modulo 65536 (stamped by the recorder;
 *              the codec leaves it zero)
 *   bytes 3-29 payload
 *
 * Key frame payload: one complete sample, absolute values.
 *
 *   uint16  sample index, modulo 65536
 *   int16   position x, y, z, mm
 *   int16   setpoint x, y, z, mm
 *   int16   roll, pitch, centidegrees
 *   int16   yaw, decidegrees
 *   uint8   motor m1..m4 (PWM / 256)
 *   uint8   battery, (mV - 2500) / 10, so 2.50-5.05 V
 *   uint8   show state (show_state_t)
 *   uint8   supervisor info, low byte
 *
 * Delta frame payload: one to three samples of 9 bytes, each relative to the
 * sample before it as the decoder reconstructs it, so rounding never builds
 * up:
 *
 *   int8    position change x, y, z, mm
 *   int8    setpoint change x, y, z, mm
 *   int8    roll, pitch change, units of 0.2 degrees
 *   uint8   mean of the four motor outputs (PWM / 256)
 *
 * In delta samples yaw, battery, show state and supervisor carry over from the
 * last key frame, and the four motors are replaced by their mean. Reconstructed
 * roll and pitch are within 0.1 degrees of the true value; positions and
 * setpoints are exact to the millimetre.
 *
 * A key frame is sent at least every keyEvery samples, and also whenever a
 * change does not fit a delta, the show state or supervisor flags change, or
 * yaw moves by more than 1 degree. A delta frame that is not full yet is sent
 * before the key frame, so frames always hold consecutive samples.
 */

#ifndef __SITARA_FLIGHT_RECORDER_CODEC_H__
#define __SITARA_FLIGHT_RECORDER_CODEC_H__

#include <stdbool.h>
#include <stdint.h>

#define FR_FRAME_SIZE 30
#define FR_FRAME_KEY 0
#define FR_FRAME_DELTA 1
#define FR_DELTA_SAMPLE_SIZE 9
#define FR_DELTA_MAX_SAMPLES 3
#define FR_ANGLE_DELTA_UNIT_CDEG 20
#define FR_YAW_KEY_THRESHOLD_DDEG 10

/** One sample as the recorder measures it, before packing. */
typedef struct {
  int16_t pos[3];      /* mm */
  int16_t setpoint[3]; /* mm */
  int16_t roll;        /* centidegrees */
  int16_t pitch;       /* centidegrees */
  int16_t yaw;         /* decidegrees */
  uint8_t motor[4];    /* PWM / 256 */
  uint16_t vbatMv;
  uint8_t showState;
  uint8_t supervisor;
} fr_sample_t;

typedef struct {
  /* The previous sample as the decoder will reconstruct it */
  int16_t pos[3];
  int16_t setpoint[3];
  int16_t roll;
  int16_t pitch;
  /* Values of the last key frame, which delta samples carry over */
  int16_t keyYaw;
  uint8_t keyShowState;
  uint8_t keySupervisor;

  uint32_t nextIndex;    /* index the next sample gets */
  uint32_t lastKeyIndex;
  uint16_t keyEvery;
  bool hasKey;

  uint8_t pending[FR_FRAME_SIZE]; /* delta frame being filled */
  uint8_t pendingCount;
} fr_codec_t;

/** Starts a new recording; the next sample becomes a key frame. */
void frCodecReset(fr_codec_t* codec, uint16_t keyEvery);

/**
 * Adds a sample. Writes the frames it completes to out (zero, one or two of
 * them, FR_FRAME_SIZE bytes each, sequence bytes left zero) and returns how
 * many.
 */
int frCodecAdd(fr_codec_t* codec, const fr_sample_t* sample, uint8_t out[2][FR_FRAME_SIZE]);

/** Writes out a delta frame that is not full yet. Returns 1 if it did, 0 if there was none. */
int frCodecFlush(fr_codec_t* codec, uint8_t out[FR_FRAME_SIZE]);

#endif // __SITARA_FLIGHT_RECORDER_CODEC_H__
