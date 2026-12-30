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

#define DEBUG_MODULE "FREC"

#include <limits.h>
#include <math.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "app_channel.h"
#include "crtp.h"
#include "debug.h"
#include "log.h"
#include "mem.h"
#include "param.h"
#include "static_mem.h"

#include "drone_show.h"
#include "flight_recorder.h"
#include "flight_recorder_codec.h"

/* ------------------------------------------------------------------------ */

/** The recorder task wakes up this often to sample and to feed the stream. */
#define TICK_MS 10

#define MIN_PERIOD_MS 10
#define MAX_PERIOD_MS 1000
#define DEFAULT_KEY_MS 1000

/**
 * Sampling period when flightrec.period is 0 (auto). Streamed, the ground
 * keeps everything, so sample fast. Not streamed, the ring is all there is:
 * 500 ms with a key frame every 10 samples fits about 1,350 samples, 11 min.
 */
#define AUTO_PERIOD_STREAMING_MS 100
#define AUTO_PERIOD_RING_ONLY_MS 500

/** Never a key frame less than this many samples apart; closer ones pack badly. */
#define MIN_KEY_EVERY 10

/** The recording stops once the drone has been on the ground this long. */
#define STOP_AFTER_GROUND_MS 2000

/**
 * The stream sends a frame only while the CRTP transmit queue (200 packets,
 * shared by every reply the drone sends) has at least this many free places,
 * so at most two of its frames wait in front of a reply to the ground. Past
 * this queue the radio holds one more packet, ready for the next poll, so two
 * are enough to fill every poll.
 */
#define STREAM_MIN_FREE_TX_PACKETS 198

/** At most this many frames per tick: 400 frames/s, far above what the radio takes. */
#define STREAM_MAX_FRAMES_PER_TICK 4

/**
 * The ring is split between main RAM and the core-coupled RAM (CCM), which the
 * recorder can use because it never hands the buffer to DMA. Measured on
 * cf21bl-2026.12-rc2 (lh): 26,952 bytes of main RAM and 11,816 bytes of CCM
 * were free; these sizes leave about 10 KB and 3.6 KB of each, as the first
 * version of the recorder did. The linker fails the build if a later firmware
 * leaves less room than this.
 */
#define MAIN_BUFFER_BYTES 16384u
#define CCM_BUFFER_BYTES 8192u

#define MAIN_CAPACITY (MAIN_BUFFER_BYTES / (uint32_t) FR_FRAME_SIZE)
#define CCM_CAPACITY (CCM_BUFFER_BYTES / (uint32_t) FR_FRAME_SIZE)
#define CAPACITY (MAIN_CAPACITY + CCM_CAPACITY)

_Static_assert(sizeof(flight_recorder_header_t) == 32, "flight recorder header must be 32 bytes");
_Static_assert(FR_FRAME_SIZE <= APPCHANNEL_MTU, "a frame must fit one app channel packet");
_Static_assert(CAPACITY < UINT16_MAX, "flight recorder capacity must fit the header");

/** Supervisor info bit set while the drone is flying, see supervisor.c */
#define SUPERVISOR_INFO_IS_FLYING (1 << 4)

typedef struct {
  uint8_t bytes[FR_FRAME_SIZE];
} frame_t;

/* ------------------------------------------------------------------------ */

static bool isInit = false;

/** Whether the recorder should start a recording at the next takeoff. */
static uint8_t isEnabled = 1;

/** Whether to send the frames over the radio as they are recorded. */
static uint8_t isStreaming = 0;

/** 1 = record now, even on the ground (bench tests); back to 0 ends the recording. */
static uint8_t isForced = 0;

/** Sampling period (0 = auto) and key frame interval for the next recording, ms. */
static uint16_t periodParamMs = 0;
static uint16_t keyParamMs = DEFAULT_KEY_MS;

static flight_recorder_header_t header;
static frame_t mainRing[MAIN_CAPACITY];
NO_DMA_CCM_SAFE_ZERO_INIT static frame_t ccmRing[CCM_CAPACITY];

static fr_codec_t codec;

/** Boot time of the next sample, ms */
static uint32_t nextSampleMs;

/** Number of the next frame the stream sends */
static uint32_t streamCursor;

/** Milliseconds the drone has spent on the ground while recording */
static uint32_t groundMs;

static struct {
  logVarId_t x, y, z;
  logVarId_t spX, spY, spZ;
  logVarId_t roll, pitch, yaw;
  logVarId_t m1, m2, m3, m4;
  logVarId_t vbat;
  logVarId_t supervisorInfo;
} vars;

/* ------------------------------------------------------------------------ */

static uint32_t handleMemGetSize(const uint8_t internal_id);
static bool handleMemRead(const uint8_t internal_id, const uint32_t memAddr, const uint8_t readLen, uint8_t* buffer);
static const MemoryHandlerDef_t memDef = {
  .type = MEM_TYPE_FLIGHT_RECORDER,
  .getSize = handleMemGetSize,
  .read = handleMemRead,
  .write = 0,
};

static frame_t* slotFor(uint32_t frameNumber);
static void startRecording(uint32_t nowMs, bool forced);
static void stopRecording(void);
static void step(uint32_t nowMs);
static void takeSample(void);
static void storeFrame(const uint8_t* bytes);
static void feedStream(void);

/* ------------------------------------------------------------------------ */

void flightRecorderInit() {
  if (isInit) {
    return;
  }

  memset(&header, 0, sizeof(header));
  memcpy(header.magic, FLIGHT_RECORDER_MAGIC, sizeof(header.magic));
  header.version = FLIGHT_RECORDER_VERSION;
  header.frameSize = FR_FRAME_SIZE;
  header.capacity = (uint16_t) CAPACITY;
  header.periodMs = AUTO_PERIOD_STREAMING_MS;
  header.status = FLIGHT_RECORDER_EMPTY;
  header.showMsAtStart = INT32_MIN;

  /* Has to happen before the system starts, like the light program player */
  memoryRegisterHandler(&memDef);

  isInit = true;
}

bool flightRecorderTest() {
  return isInit;
}

void flightRecorderRun() {
  vars.x = logGetVarId("stateEstimate", "x");
  vars.y = logGetVarId("stateEstimate", "y");
  vars.z = logGetVarId("stateEstimate", "z");
  vars.spX = logGetVarId("ctrltarget", "x");
  vars.spY = logGetVarId("ctrltarget", "y");
  vars.spZ = logGetVarId("ctrltarget", "z");
  vars.roll = logGetVarId("stateEstimate", "roll");
  vars.pitch = logGetVarId("stateEstimate", "pitch");
  vars.yaw = logGetVarId("stateEstimate", "yaw");
  vars.m1 = logGetVarId("motor", "m1");
  vars.m2 = logGetVarId("motor", "m2");
  vars.m3 = logGetVarId("motor", "m3");
  vars.m4 = logGetVarId("motor", "m4");
  vars.vbat = logGetVarId("pm", "vbat");
  vars.supervisorInfo = logGetVarId("supervisor", "info");

  DEBUG_PRINT("Flight recorder ready: %d frames of %d bytes.\n", (int) CAPACITY, FR_FRAME_SIZE);

  TickType_t lastWake = xTaskGetTickCount();
  while (1) {
    vTaskDelayUntil(&lastWake, M2T(TICK_MS));
    step(T2M(xTaskGetTickCount()));
  }
}

/* ------------------------------------------------------------------------ */

static float readFloat(logVarId_t id) {
  return logVarIdIsValid(id) ? logGetFloat(id) : 0.0f;
}

static unsigned int readUint(logVarId_t id) {
  return logVarIdIsValid(id) ? logGetUint(id) : 0;
}

static int16_t clampToInt16(float value) {
  if (!isfinite(value)) {
    return 0;
  }
  if (value > INT16_MAX) {
    return INT16_MAX;
  }
  if (value < INT16_MIN) {
    return INT16_MIN;
  }
  return (int16_t) lrintf(value);
}

static bool isFlying() {
  return (readUint(vars.supervisorInfo) & SUPERVISOR_INFO_IS_FLYING) != 0;
}

static bool isInAirborneShowState(show_state_t state) {
  switch (state) {
    case STATE_TAKEOFF:
    case STATE_PERFORMING_SHOW:
    case STATE_LANDING:
    case STATE_LANDING_LOW_BATTERY:
      return true;
    default:
      return false;
  }
}

static uint16_t clampPeriod(uint16_t ms) {
  if (ms < MIN_PERIOD_MS) {
    ms = MIN_PERIOD_MS;
  }
  if (ms > MAX_PERIOD_MS) {
    ms = MAX_PERIOD_MS;
  }
  return (uint16_t) (ms / TICK_MS * TICK_MS);
}

static void step(uint32_t nowMs) {
  show_state_t state = droneShowGetState();

  if (header.status != FLIGHT_RECORDER_RECORDING) {
    if (isEnabled && (isForced || isFlying() || state == STATE_TAKEOFF)) {
      startRecording(nowMs, isForced);
    }
  } else if (header.flags & FLIGHT_RECORDER_FLAG_FORCED) {
    if (!isForced) {
      stopRecording();
    }
  } else if (isFlying() || isInAirborneShowState(state)) {
    groundMs = 0;
  } else {
    groundMs += TICK_MS;
    if (groundMs >= STOP_AFTER_GROUND_MS) {
      stopRecording();
    }
  }

  if (header.status == FLIGHT_RECORDER_RECORDING && (int32_t) (nowMs - nextSampleMs) >= 0) {
    takeSample();
    nextSampleMs += header.periodMs;
    if ((int32_t) (nowMs - nextSampleMs) >= 0) {
      /* More than a period behind (the task was starved): skip ahead, keeping the grid */
      uint32_t behind = nowMs - nextSampleMs;
      nextSampleMs += (behind / header.periodMs + 1) * header.periodMs;
    }
  }

  feedStream();
}

static void startRecording(uint32_t nowMs, bool forced) {
  int32_t showMs = droneShowGetMillisecondsSinceStart();
  uint16_t periodMs = clampPeriod(periodParamMs != 0 ? periodParamMs
    : (isStreaming ? AUTO_PERIOD_STREAMING_MS : AUTO_PERIOD_RING_ONLY_MS));
  uint16_t keyEvery = (uint16_t) (keyParamMs / periodMs);
  if (keyEvery < MIN_KEY_EVERY) {
    keyEvery = MIN_KEY_EVERY;
  }

  if (streamCursor < header.framesWritten) {
    DEBUG_PRINT("New recording: %d frames of the last one were never streamed.\n",
                (int) (header.framesWritten - streamCursor));
  }

  header.framesWritten = 0;
  header.framesDropped = 0;
  header.periodMs = periodMs;
  header.keyEvery = keyEvery;
  header.flags = (showMs == INT32_MIN) ? FLIGHT_RECORDER_FLAG_NO_SHOW_CLOCK : 0;
  if (forced) {
    header.flags |= FLIGHT_RECORDER_FLAG_FORCED;
  }
  header.session++;
  header.showMsAtStart = showMs;
  header.bootMsAtStart = nowMs;
  header.status = FLIGHT_RECORDER_RECORDING;

  frCodecReset(&codec, header.keyEvery);
  nextSampleMs = nowMs;
  streamCursor = 0;
  groundMs = 0;
}

static void stopRecording() {
  uint8_t frame[FR_FRAME_SIZE];
  if (frCodecFlush(&codec, frame)) {
    storeFrame(frame);
  }
  header.status = FLIGHT_RECORDER_COMPLETE;
  DEBUG_PRINT("Flight recorded: %d samples in %d frames at %d ms.\n",
              (int) codec.nextIndex, (int) header.framesWritten, (int) header.periodMs);
}

static void takeSample() {
  fr_sample_t s;

  s.pos[0] = clampToInt16(readFloat(vars.x) * 1000.0f);
  s.pos[1] = clampToInt16(readFloat(vars.y) * 1000.0f);
  s.pos[2] = clampToInt16(readFloat(vars.z) * 1000.0f);
  s.setpoint[0] = clampToInt16(readFloat(vars.spX) * 1000.0f);
  s.setpoint[1] = clampToInt16(readFloat(vars.spY) * 1000.0f);
  s.setpoint[2] = clampToInt16(readFloat(vars.spZ) * 1000.0f);
  s.roll = clampToInt16(readFloat(vars.roll) * 100.0f);
  s.pitch = clampToInt16(readFloat(vars.pitch) * 100.0f);
  s.yaw = clampToInt16(readFloat(vars.yaw) * 10.0f);
  s.motor[0] = (uint8_t) (readUint(vars.m1) >> 8);
  s.motor[1] = (uint8_t) (readUint(vars.m2) >> 8);
  s.motor[2] = (uint8_t) (readUint(vars.m3) >> 8);
  s.motor[3] = (uint8_t) (readUint(vars.m4) >> 8);

  float vbat = readFloat(vars.vbat) * 1000.0f;
  s.vbatMv = (vbat > 0 && vbat < UINT16_MAX) ? (uint16_t) vbat : 0;
  s.showState = (uint8_t) droneShowGetState();
  s.supervisor = (uint8_t) (readUint(vars.supervisorInfo) & 0xFF);

  uint8_t frames[2][FR_FRAME_SIZE];
  int n = frCodecAdd(&codec, &s, frames);
  for (int i = 0; i < n; i++) {
    storeFrame(frames[i]);
  }
}

static void storeFrame(const uint8_t* bytes) {
  uint32_t number = header.framesWritten;
  frame_t* slot = slotFor(number);

  memcpy(slot->bytes, bytes, FR_FRAME_SIZE);
  slot->bytes[1] = (uint8_t) (number & 0xFF);
  slot->bytes[2] = (uint8_t) ((number >> 8) & 0xFF);

  header.framesWritten = number + 1;
  if (header.framesWritten > CAPACITY) {
    header.flags |= FLIGHT_RECORDER_FLAG_WRAPPED;
  }
}

/**
 * Sends frames the stream has not sent yet, oldest first, while the radio
 * queue has room. Frames the ring has overwritten in the meantime are counted
 * as dropped and skipped.
 */
static void feedStream() {
  static bool wasStreaming = false;

  if (isStreaming && !wasStreaming && header.status != FLIGHT_RECORDER_RECORDING) {
    /*
     * Switched on between recordings: the last recording is not sent. Its
     * frame numbers would be taken for the next recording's, since frames
     * carry no session; the ground reads it from the ring instead.
     */
    streamCursor = header.framesWritten;
  }
  wasStreaming = isStreaming;

  if (!isStreaming || header.status == FLIGHT_RECORDER_EMPTY || !crtpIsConnected()) {
    return;
  }

  uint32_t written = header.framesWritten;
  if (written > CAPACITY && streamCursor < written - CAPACITY) {
    header.framesDropped += (written - CAPACITY) - streamCursor;
    streamCursor = written - CAPACITY;
  }

  for (int i = 0; i < STREAM_MAX_FRAMES_PER_TICK && streamCursor < written; i++) {
    if (crtpGetFreeTxQueuePackets() < STREAM_MIN_FREE_TX_PACKETS) {
      break;
    }
    if (!appchannelSendDataPacket(slotFor(streamCursor)->bytes, FR_FRAME_SIZE)) {
      break;
    }
    streamCursor++;
  }
}

static frame_t* slotFor(uint32_t frameNumber) {
  uint32_t index = frameNumber % CAPACITY;
  return index < MAIN_CAPACITY ? &mainRing[index] : &ccmRing[index - MAIN_CAPACITY];
}

/* ------------------------------------------------------------------------ */

static uint32_t handleMemGetSize(const uint8_t internal_id) {
  return sizeof(header) + CAPACITY * FR_FRAME_SIZE;
}

/**
 * Serves the header followed by the ring slots, as if they were one block.
 * Slot k holds frame number n where n % capacity == k; the frame's own bytes
 * 1-2 tell which recording frame it is.
 */
static bool handleMemRead(const uint8_t internal_id, const uint32_t memAddr, const uint8_t readLen, uint8_t* buffer) {
  if (memAddr + readLen > handleMemGetSize(internal_id)) {
    return false;
  }

  for (uint8_t i = 0; i < readLen; i++) {
    uint32_t addr = memAddr + i;
    if (addr < sizeof(header)) {
      buffer[i] = ((const uint8_t*) &header)[addr];
    } else {
      uint32_t offset = addr - sizeof(header);
      uint32_t index = offset / FR_FRAME_SIZE;
      const frame_t* slot = index < MAIN_CAPACITY ? &mainRing[index] : &ccmRing[index - MAIN_CAPACITY];
      buffer[i] = slot->bytes[offset % FR_FRAME_SIZE];
    }
  }

  return true;
}

/* ------------------------------------------------------------------------ */

/**
 * [Sitara] Onboard flight recorder.
 */
PARAM_GROUP_START(flightrec)
/**
 * @brief Record each flight into RAM (0 = off)
 */
PARAM_ADD(PARAM_UINT8, enable, &isEnabled)
/**
 * @brief Send the recording over the radio as it is made, on the app channel (1 = on)
 */
PARAM_ADD(PARAM_UINT8, stream, &isStreaming)
/**
 * @brief 1 = record now, even on the ground; back to 0 ends that recording
 */
PARAM_ADD(PARAM_UINT8, force, &isForced)
/**
 * @brief Time between samples of the next recording, ms (10-1000, a multiple of 10); 0 = auto, 100 ms streamed, 500 ms not
 */
PARAM_ADD(PARAM_UINT16, period, &periodParamMs)
/**
 * @brief A full key frame at least this often, ms (and at least every 10 samples)
 */
PARAM_ADD(PARAM_UINT16, keyms, &keyParamMs)
PARAM_GROUP_STOP(flightrec)

/**
 * [Sitara] Onboard flight recorder.
 */
LOG_GROUP_START(flightrec)
/**
 * @brief 0 = empty, 1 = recording, 2 = flight recorded
 */
LOG_ADD(LOG_UINT8, status, &header.status)
/**
 * @brief Frames written in this recording
 */
LOG_ADD(LOG_UINT32, frames, &header.framesWritten)
/**
 * @brief Frames the stream has handed to the radio
 */
LOG_ADD(LOG_UINT32, sent, &streamCursor)
/**
 * @brief Frames overwritten before the stream could send them
 */
LOG_ADD(LOG_UINT32, dropped, &header.framesDropped)
/**
 * @brief Recording number since boot
 */
LOG_ADD(LOG_UINT16, session, &header.session)
LOG_GROUP_STOP(flightrec)
