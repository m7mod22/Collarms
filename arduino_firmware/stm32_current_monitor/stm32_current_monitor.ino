// stm32_current_monitor.ino - Collarms_Firmware_V1 STM32F103C8T6 6-channel shunt monitor
// Referenced to MOT_RTN on PCB v2 (arm_controller_24v).
// Flash via top 4-pin SWD header with BOOT0=0, BOOT1=0 (ST-Link V2, STM32duino core).

#include <Arduino.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "stm32_config.h"
#include "stm32_math.h"

// Explicitly bind USART1 to PA10 (RX1) / PA9 (TX1) regardless of STM32duino USB/Serial menu settings
HardwareSerial StmUart(PA10, PA9);

static uint16_t zeroOffsets[NUM_JOINTS] = {0};
static float    emaMa[NUM_JOINTS]       = {0.0f};
static int32_t  ocpThreshMa[NUM_JOINTS];
static uint8_t  ocpHits[NUM_JOINTS]     = {0};
static bool     ocpLatched              = false;

static uint32_t lastTxMs = 0;
static char     rxBuf[80];
static uint8_t  rxIdx = 0;

static uint8_t calcCRC8(const uint8_t* data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (uint8_t)((crc & 0x80) ? ((crc << 1) ^ 0x07) : (crc << 1));
    }
  }
  return crc;
}

static void sendFrame(const char* body) {
  size_t len = strlen(body);
  uint8_t crc = calcCRC8((const uint8_t*)body, len);
  char tail[6];
  snprintf(tail, sizeof(tail), "*%02X\n", crc);
  StmUart.print(body);
  StmUart.print(tail);
}

static int hexNibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
  if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
  return -1;
}

static void handleCommand(char* line) {
  char* star = strrchr(line, '*');
  if (!star || star == line) return;
  int hi = hexNibble(star[1]);
  int lo = hexNibble(star[2]);
  if (hi < 0 || lo < 0 || star[3] != '\0') return;
  size_t bodyLen = (size_t)(star - line);
  if (calcCRC8((const uint8_t*)line, bodyLen) != (uint8_t)((hi << 4) | lo)) return;
  *star = '\0';

  char* savePtr = nullptr;
  char* verb = strtok_r(line, " ", &savePtr);
  if (!verb) return;

  if (strcmp(verb, "PING") == 0) {
    sendFrame("PONG");
  } else if (strcmp(verb, "CLEAR_OCP") == 0) {
    ocpLatched = false;
    for (uint8_t i = 0; i < NUM_JOINTS; i++) ocpHits[i] = 0;
    digitalWrite(OC_ALERT_OUT_PIN, HIGH);
  } else if (strcmp(verb, "SET_OCP") == 0) {
    int32_t parsed[NUM_JOINTS];
    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
      char* tok = strtok_r(nullptr, " ", &savePtr);
      if (!tok) return;
      long v = strtol(tok, nullptr, 10);
      if (v < 200L || v > 10000L) return;
      parsed[i] = (int32_t)v;
    }
    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
      ocpThreshMa[i] = parsed[i];
    }
  }
}

static void pollUart() {
  while (StmUart.available() > 0) {
    char c = (char)StmUart.read();
    if (c == '\r') continue;
    if (c == '\n') {
      rxBuf[rxIdx] = '\0';
      rxIdx = 0;
      if (rxBuf[0] != '\0') handleCommand(rxBuf);
    } else if (rxIdx < sizeof(rxBuf) - 1) {
      rxBuf[rxIdx++] = c;
    } else {
      rxIdx = 0;
    }
  }
}

void setup() {
  pinMode(OC_ALERT_OUT_PIN, OUTPUT);
  digitalWrite(OC_ALERT_OUT_PIN, HIGH); // Idle HIGH (normal), LOW on OCP trip
  pinMode(LED_STATUS_PIN, OUTPUT);
  digitalWrite(LED_STATUS_PIN, HIGH);   // PC13 active-LOW off

  analogReadResolution(12);             // Force full 0..4095 resolution on STM32duino
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    pinMode(SHUNT_ADC_PINS[i], INPUT_ANALOG);
    ocpThreshMa[i] = DEFAULT_OCP_THRESH_MA[i];
  }

  StmUart.begin(STM32_UART_BAUD);

  // Brief settle while Mega holds D34/D39 disabled, then measure zero-current offsets
  delay(80);
  uint32_t sums[NUM_JOINTS] = {0};
  for (uint8_t s = 0; s < BOOT_CAL_SAMPLES; s++) {
    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
      sums[i] += (uint32_t)analogRead(SHUNT_ADC_PINS[i]);
    }
    delayMicroseconds(200);
  }
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    uint16_t avg = (uint16_t)(sums[i] / BOOT_CAL_SAMPLES);
    // Guard against hot-reset while motors are drawing current
    zeroOffsets[i] = (avg <= BOOT_CAL_MAX_ADC) ? avg : 0U;
    emaMa[i] = 0.0f;
  }
}

void loop() {
  pollUart();

  // Fast shunt sampling & hardware OC_ALERT detection
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    uint16_t raw = (uint16_t)analogRead(SHUNT_ADC_PINS[i]);
    int32_t ma = shuntAdcToMilliamps(raw, zeroOffsets[i]);
    emaMa[i] = 0.85f * emaMa[i] + 0.15f * (float)ma;

    if (!ocpLatched) {
      if (ma > ocpThreshMa[i]) {
        if (ocpHits[i] < 255) ocpHits[i]++;
        if (ocpHits[i] >= OCP_CONSECUTIVE_HITS) {
          ocpLatched = true;
          digitalWrite(OC_ALERT_OUT_PIN, LOW); // Hardware interrupt to Mega D2
          digitalWrite(LED_STATUS_PIN, LOW);   // Light PC13 LED on trip
          char ocpBody[32];
          snprintf(ocpBody, sizeof(ocpBody), "OCP %u %ld", (unsigned)(i + 1), (long)ma);
          sendFrame(ocpBody);
        }
      } else {
        ocpHits[i] = 0;
      }
    }
  }

  uint32_t now = millis();
  if ((now - lastTxMs) >= TELEMETRY_INTERVAL_MS) {
    lastTxMs = now;
    if (!ocpLatched) {
      digitalWrite(LED_STATUS_PIN, ((now / 500UL) % 2UL) ? HIGH : LOW);
    }
    char body[64];
    snprintf(body, sizeof(body), "I %ld %ld %ld %ld %ld %ld",
             (long)(emaMa[0] + 0.5f), (long)(emaMa[1] + 0.5f),
             (long)(emaMa[2] + 0.5f), (long)(emaMa[3] + 0.5f),
             (long)(emaMa[4] + 0.5f), (long)(emaMa[5] + 0.5f));
    sendFrame(body);
  }
}
