#pragma once
#ifndef RX_h
#define RX_h

/* failsafeState() return values (0 = OK). SBUS_SIGNAL_FAILSAFE (0x03) is defined in SBUS.h. */
#define RX_FAILSAFE_TIMEOUT 0x04  // no valid SBUS frame received within RX_TIMEOUT_MS (or none yet)

void initSbus();
void readRx();

float chThrottle();
int chRoll();
int chPitch();
int chYaw();
int chAux1();
int chAux2();
int chAux3();
int chAux4();
float chAuxPot1();
float chAuxPot2();
int failsafeState();

#endif
