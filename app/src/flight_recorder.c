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

#include "debug.h"
#include "log.h"
#include "mem.h"
#include "param.h"
#include "static_mem.h"

#include "drone_show.h"
#include "flight_recorder.h"

/* ------------------------------------------------------------------------ */

/** Base sampling period. The recorder doubles it each time the buffer fills. */
#define BASE_PERIOD_MS 100

/** The recording stops once the drone has been on the ground this long. */
#define STOP_AFTER_GROUND_MS 2000

/**
 * The buffer is split between main RAM and the core-coupled RAM (CCM), which
 * the recorder can use because it never hands the buffer to DMA. Measured on
 * cf21bl-2026.12-rc2 (lh): 26,952 bytes of main RAM and 11,816 bytes of CCM
 * were free; these sizes leave about 10 KB and 3.6 KB of each. The linker
 * fails the build if a later firmware leaves less room than this.
 */
#define MAIN_BUFFER_BYTES 16384
#define CCM_BUFFER_BYTES 8192

#define SAMPLE_SIZE (sizeof(flight_recorder_sample_t))
#define MAIN_CAPACITY (MAIN_BUFFER_BYTES / SAMPLE_SIZE)
#define CCM_CAPACITY (CCM_BUFFER_BYTES / SAMPLE_SIZE)
#define CAPACITY (MAIN_CAPACITY + CCM_CAPACITY)

_Static_assert(sizeof(flight_recorder_header_t) == 32, "flight recorder header must be 32 bytes");
_Static_assert(sizeof(flight_recorder_sample_t) == 28, "flight recorder sample must be 28 bytes");
_Static_assert(CAPACITY < UINT16_MAX, "flight recorder capacity must fit the header");

/** Supervisor info bit set while the drone is flying, see supervisor.c */
#define SUPERVISOR_INFO_IS_FLYING (1 << 4)

/* ------------------------------------------------------------------------ */

static bool isInit = false;

/** Whether the recorder should start a recording at the next takeoff. */
static uint8_t isEnabled = 1;

static flight_recorder_header_t header;
static flight_recorder_sample_t mainBuffer[MAIN_CAPACITY];
NO_DMA_CCM_SAFE_ZERO_INIT static flight_recorder_sample_t ccmBuffer[CCM_CAPACITY];

/** Ticks of the base period since the last sample was taken */
static uint16_t ticksSinceSample;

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

static flight_recorder_sample_t* sampleAt(uint16_t index);
static void startRecording(uint32_t nowMs);
static void step(uint32_t nowMs);
static void takeSample(uint32_t nowMs);
static void halveRate(void);

/* ------------------------------------------------------------------------ */

void flightRecorderInit() {
  if (isInit) {
    return;
  }

  memset(&header, 0, sizeof(header));
  memcpy(header.magic, FLIGHT_RECORDER_MAGIC, sizeof(header.magic));
  header.version = FLIGHT_RECORDER_VERSION;
  header.sampleSize = SAMPLE_SIZE;
  header.capacity = CAPACITY;
  header.periodMs = BASE_PERIOD_MS;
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

  DEBUG_PRINT("Flight recorder ready: %d samples at %d ms.\n", CAPACITY, BASE_PERIOD_MS);

  TickType_t lastWake = xTaskGetTickCount();
  while (1) {
    vTaskDelayUntil(&lastWake, M2T(BASE_PERIOD_MS));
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

static void step(uint32_t nowMs) {
  show_state_t state = droneShowGetState();
  bool airborne = isFlying() || isInAirborneShowState(state);

  if (header.status != FLIGHT_RECORDER_RECORDING) {
    if (isEnabled && (isFlying() || state == STATE_TAKEOFF)) {
      startRecording(nowMs);
      takeSample(nowMs);
    }
    return;
  }

  ticksSinceSample++;
  if (ticksSinceSample * BASE_PERIOD_MS >= header.periodMs) {
    takeSample(nowMs);
  }

  if (airborne) {
    groundMs = 0;
  } else {
    groundMs += BASE_PERIOD_MS;
    if (groundMs >= STOP_AFTER_GROUND_MS) {
      header.status = FLIGHT_RECORDER_COMPLETE;
      DEBUG_PRINT("Flight recorded: %d samples at %d ms.\n", header.count, header.periodMs);
    }
  }
}

static void startRecording(uint32_t nowMs) {
  int32_t showMs = droneShowGetMillisecondsSinceStart();

  header.count = 0;
  header.periodMs = BASE_PERIOD_MS;
  header.flags = (showMs == INT32_MIN) ? FLIGHT_RECORDER_FLAG_NO_SHOW_CLOCK : 0;
  header.session++;
  header.showMsAtStart = showMs;
  header.bootMsAtStart = nowMs;
  header.status = FLIGHT_RECORDER_RECORDING;

  groundMs = 0;
}

static void takeSample(uint32_t nowMs) {
  if (header.count >= CAPACITY) {
    halveRate();
  }

  flight_recorder_sample_t* sample = sampleAt(header.count);

  sample->t10ms = (uint16_t) ((nowMs - header.bootMsAtStart) / 10);
  sample->pos[0] = clampToInt16(readFloat(vars.x) * 1000.0f);
  sample->pos[1] = clampToInt16(readFloat(vars.y) * 1000.0f);
  sample->pos[2] = clampToInt16(readFloat(vars.z) * 1000.0f);
  sample->setpoint[0] = clampToInt16(readFloat(vars.spX) * 1000.0f);
  sample->setpoint[1] = clampToInt16(readFloat(vars.spY) * 1000.0f);
  sample->setpoint[2] = clampToInt16(readFloat(vars.spZ) * 1000.0f);
  sample->roll = clampToInt16(readFloat(vars.roll) * 100.0f);
  sample->pitch = clampToInt16(readFloat(vars.pitch) * 100.0f);
  sample->yaw = clampToInt16(readFloat(vars.yaw) * 10.0f);
  sample->motor[0] = (uint8_t) (readUint(vars.m1) >> 8);
  sample->motor[1] = (uint8_t) (readUint(vars.m2) >> 8);
  sample->motor[2] = (uint8_t) (readUint(vars.m3) >> 8);
  sample->motor[3] = (uint8_t) (readUint(vars.m4) >> 8);

  float vbat = readFloat(vars.vbat) * 1000.0f;
  sample->vbatMv = (vbat > 0 && vbat < UINT16_MAX) ? (uint16_t) vbat : 0;
  sample->showState = (uint8_t) droneShowGetState();
  sample->supervisor = (uint8_t) (readUint(vars.supervisorInfo) & 0xFF);

  header.count++;
  ticksSinceSample = 0;
}

/**
 * Keeps every second sample and doubles the sampling period, so the recording
 * still covers the whole flight.
 */
static void halveRate() {
  uint16_t kept = header.count / 2;

  for (uint16_t i = 0; i < kept; i++) {
    *sampleAt(i) = *sampleAt(2 * i);
  }

  header.count = kept;
  header.periodMs *= 2;
  header.flags |= FLIGHT_RECORDER_FLAG_DECIMATED;
}

static flight_recorder_sample_t* sampleAt(uint16_t index) {
  return index < MAIN_CAPACITY ? &mainBuffer[index] : &ccmBuffer[index - MAIN_CAPACITY];
}

/* ------------------------------------------------------------------------ */

static uint32_t handleMemGetSize(const uint8_t internal_id) {
  return sizeof(header) + CAPACITY * SAMPLE_SIZE;
}

/**
 * Serves the header followed by the samples, as if they were one block. Bytes
 * past the last recorded sample read as whatever the buffer holds; the
 * header's count says how many are valid.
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
      const uint8_t* sample = (const uint8_t*) sampleAt(offset / SAMPLE_SIZE);
      buffer[i] = sample[offset % SAMPLE_SIZE];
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
 * @brief Record each flight into RAM for download after landing (0 = off)
 */
PARAM_ADD(PARAM_UINT8, enable, &isEnabled)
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
 * @brief Number of samples recorded
 */
LOG_ADD(LOG_UINT16, count, &header.count)
/**
 * @brief Recording number since boot
 */
LOG_ADD(LOG_UINT16, session, &header.session)
LOG_GROUP_STOP(flightrec)
