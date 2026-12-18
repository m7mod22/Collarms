// stm32_link.h - Serial1 (115200) & D2 (INT0) OC_ALERT bridge to STM32F103C8T6 Blue Pill

#ifndef COLLARMS_STM32_LINK_H
#define COLLARMS_STM32_LINK_H

#include <Arduino.h>
#include "config.h"

void initStm32Link();

// Polls Serial1 & D2 OC_ALERT. Returns true if an overcurrent fault tripped
// (with jointOut 1..6 or 0 if hardware pin D2 tripped before Serial1 frame arrived).
bool pollStm32Link(uint32_t nowMs, uint8_t &jointOut, int32_t &maOut);

// Updates soft/hard OCP threshold (in mA) and pushes SET_OCP to STM32 over Serial1.
void setOcpLimitMa(int32_t limitMa);
int32_t getOcpLimitMa();
void sendStm32ClearOcp();
bool isOcAlertLineActive();

#endif
