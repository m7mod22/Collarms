// protocol.h - Unified Protocol 2.1 parser and telemetry emitters

#ifndef COLLARMS_PROTOCOL_H
#define COLLARMS_PROTOCOL_H

#include <Arduino.h>
#include "config.h"
#include "types.h"

void pollSerial();
void checkWatchdog(uint32_t nowMs);

void sendReadyMessage();
void sendPosMessage(bool allowDrop = true);
void sendEnvMessage();
void sendLossMessage(bool allowDrop = true);
void sendCtrlMessage();
void sendStatusMessage(const char* text = nullptr);
void sendDoneMessage(uint16_t seq);
void sendEvtLimit(uint8_t jointId);
void sendCalResult(uint8_t jointId, long steps, bool beforeOk, float beforeDeg, bool afterOk, float afterDeg);

#endif
