#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "config.h"
#include "types.h"
#include "crc8.h"
#include "math_utils.h"
#include "stm32_proto.h"
#include "stm32_math.h"

static int gPassed = 0;

#define CHECK(expr)                                                          \
  do {                                                                       \
    if (!(expr)) {                                                           \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr);  \
      return 1;                                                              \
    }                                                                        \
    gPassed++;                                                               \
  } while (0)

int main() {
  // 1. CRC-8 standard check value
  const char* checkStr = "123456789";
  CHECK(calcCRC8(reinterpret_cast<const uint8_t*>(checkStr), 9) == 0xF4);

  // 2. wrapAngleDeg into [-180, 180)
  CHECK(std::fabs(wrapAngleDeg(0.0f) - 0.0f) < 1e-4f);
  CHECK(std::fabs(wrapAngleDeg(180.0f) - (-180.0f)) < 1e-4f);
  CHECK(std::fabs(wrapAngleDeg(-180.0f) - (-180.0f)) < 1e-4f);
  CHECK(std::fabs(wrapAngleDeg(359.5f) - (-0.5f)) < 1e-3f);
  CHECK(std::fabs(wrapAngleDeg(-270.0f) - 90.0f) < 1e-3f);

  // 3. Deadband correction math (unwrapped multi-turn) and step sign
  // Target +10.0, encoder +9.0 -> err = +1.0 -> +44 steps needed (step_count -= 44 -> rem = +44)
  CHECK(computeCorrectionSteps(10.0f, 9.0f, 0.5f, 0.5f, 88.8889f, 20L) == 20L);
  CHECK(computeCorrectionSteps(10.0f, 9.6f, 0.5f, 0.5f, 88.8889f, 20L) == 0L);   // inside deadband
  CHECK(computeCorrectionSteps(10.0f, 10.8f, 0.2f, 0.5f, 20.0f, 20L) == -8L);   // negative corr
  // Seam wrap helper still handles [-180, 180)
  CHECK(std::fabs(wrapAngleDeg(-179.5f - 179.5f) - 1.0f) < 1e-3f);

  // 3b. Multi-turn AS5600 unwrapping across +/-180 seam up to +/-200 deg
  float prevSingle = 0.0f, unwrapped = 0.0f;
  bool hasPrev = false;
  CHECK(std::fabs(updateUnwrappedEncoderDeg(170.0f, prevSingle, hasPrev, unwrapped) - 170.0f) < 1e-4f);
  CHECK(std::fabs(updateUnwrappedEncoderDeg(-175.0f, prevSingle, hasPrev, unwrapped) - 185.0f) < 1e-4f);
  CHECK(std::fabs(updateUnwrappedEncoderDeg(-160.0f, prevSingle, hasPrev, unwrapped) - 200.0f) < 1e-4f);
  CHECK(computeCorrectionSteps(200.0f, unwrapped, 0.5f, 0.5f, 66.6667f, 20L) == 0L);
  CHECK(computeCorrectionSteps(200.0f, 199.0f, 0.5f, 0.5f, 66.6667f, 20L) == 20L);

  // 3c. Firmware-owned editable ratios & Drive datasheet joint limits
  CHECK(std::fabs(defaultStepsPerDeg(0) - ((200.0f * 16.0f * 7.5f * 1.0f) / 360.0f)) < 1e-3f);
  CHECK(std::fabs(defaultStepsPerDeg(5) - ((200.0f * 16.0f * 1.0f * 1.0f) / 360.0f)) < 1e-3f);
  CHECK(DEFAULT_JOINT_MIN_DEG[0] == -200.0f && DEFAULT_JOINT_MAX_DEG[0] == 200.0f);
  CHECK(DEFAULT_JOINT_MIN_DEG[1] == -30.0f  && DEFAULT_JOINT_MAX_DEG[1] == 200.0f);
  CHECK(DEFAULT_JOINT_MIN_DEG[2] == -120.0f && DEFAULT_JOINT_MAX_DEG[2] == 150.0f);
  CHECK(DEFAULT_JOINT_MIN_DEG[3] == -200.0f && DEFAULT_JOINT_MAX_DEG[3] == 200.0f);
  CHECK(DEFAULT_JOINT_MIN_DEG[4] == -170.0f && DEFAULT_JOINT_MAX_DEG[4] == 170.0f);
  CHECK(DEFAULT_JOINT_MIN_DEG[5] == -200.0f && DEFAULT_JOINT_MAX_DEG[5] == 200.0f);

  // 4. NTC B3950 100k + 10k pull-up math
  float tempC = 0.0f;
  CHECK(!ntcAdcToCelsius(2, tempC));
  CHECK(!ntcAdcToCelsius(1020, tempC));
  CHECK(ntcAdcToCelsius(930, tempC));
  CHECK(tempC > 24.5f && tempC < 25.5f);
  CHECK(ntcAdcToCelsius(571, tempC));
  CHECK(tempC > 78.5f && tempC < 81.5f);

  // 5. Shunt ADC -> mA conversion (0.2 ohm, 3.3 V ref, 12-bit)
  CHECK(shuntAdcToMilliamps(10, 15) == 0);
  int32_t ma2A = shuntAdcToMilliamps(496, 0);
  CHECK(ma2A >= 1980 && ma2A <= 2020);

  // 6. STM32 <-> Mega CRC-8 telemetry & OCP parsing
  const char* body = "I 420 1850 310 290 0 150";
  uint8_t crc = calcCRC8(reinterpret_cast<const uint8_t*>(body), std::strlen(body));
  char frame[64];
  std::snprintf(frame, sizeof(frame), "%s*%02X", body, crc);

  int32_t outMa[NUM_JOINTS] = {0};
  uint8_t ocpJoint = 0;
  int32_t ocpMa = 0;
  Stm32FrameType ftype = parseStm32Frame(frame, outMa, ocpJoint, ocpMa);
  CHECK(ftype == STM32_FRAME_CURRENTS);
  CHECK(outMa[0] == 420 && outMa[1] == 1850 && outMa[5] == 150);

  frame[std::strlen(frame) - 1] ^= 0x01;
  CHECK(parseStm32Frame(frame, outMa, ocpJoint, ocpMa) == STM32_FRAME_INVALID);

  const char* ocpBody = "OCP 2 4600";
  crc = calcCRC8(reinterpret_cast<const uint8_t*>(ocpBody), std::strlen(ocpBody));
  std::snprintf(frame, sizeof(frame), "%s*%02X", ocpBody, crc);
  ftype = parseStm32Frame(frame, outMa, ocpJoint, ocpMa);
  CHECK(ftype == STM32_FRAME_OCP && ocpJoint == 2 && ocpMa == 4600);

  // 7. PCB v2 pin & NEMA 17 OCP threshold alignment
  CHECK(JOINT_STEP_PINS[1] == 23);
  CHECK(JOINT_DIR_PINS[1] == 29);
  CHECK(TB2_ENA_PIN == 39);
  CHECK(DRV_EN_PIN == 34);
  CHECK(FAULT_PINS[1] == 0);
  CHECK(GRIPPER_PIN == 46);
  CHECK(BUZZER_PIN == 45);
  CHECK(OC_ALERT_PIN == 2);
  CHECK(NEMA17_OCP_CAP_MA == 2600L);
  CHECK(BTN_CLUTCH_PIN == 48 && BTN_GRIP_PIN == 49 && BTN_START_PIN == 47);

  // 8. Lost steps accumulator & LOSS telemetry interval
  uint32_t lossAcc = 0;
  accumulateLostSteps(lossAcc, -14);
  accumulateLostSteps(lossAcc, 6);
  CHECK(lossAcc == 20UL);
  accumulateLostSteps(lossAcc, 0);
  CHECK(lossAcc == 20UL);
  lossAcc = 0xFFFFFFFCUL;
  accumulateLostSteps(lossAcc, 100);
  CHECK(lossAcc == 0xFFFFFFFFUL);
  CHECK(LOSS_INTERVAL_MS == 500UL);

  std::printf("PASS: %d C++ assertions succeeded\n", gPassed);
  return 0;
}
