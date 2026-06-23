/*
 * epos4_can.ino
 * Tomoyuki Takahata
 * 2025/1/9
 */

#include "epos4_canopen.h"

const bool DEBUG_PRINT = false;

const int SPI_CS_PIN = 9;
const int CAN_INT_PIN = 2;

const int SWITCH_PIN = 5;

uint8_t node_id_min = 1;
uint8_t node_id_max = 6;
const uint32_t profile_velocity = 1000;
const uint32_t profile_accel = 10000;
const uint32_t profile_decel = 10000;

int32_t target_position = 40000;

mcp2515_can can_module(SPI_CS_PIN);  // Set CS pin
Epos4Canopen maxon(&can_module, DEBUG_PRINT);

void setup() {
  unsigned int period_us = 1000;

  pinMode(SWITCH_PIN, INPUT_PULLUP);
  Serial.begin(9600);
  Serial.println("Start");

  // Start CAN module
  maxon.begin();

  for (int node_id = node_id_min; node_id <= node_id_max; node_id++) {
    // A Modes of operation 0x6060-00 0x01 (Profile Position Mode)
    maxon.sendModesOfOperationPPM(node_id);

    delayMicroseconds(period_us);

    // B1 Following error window 0x6065-00 User-specific [2'000 inc]

    // B2 Max profile velocity 0x607F-00 Motor-specific [50'000 rpm]

    // B3 Profile velocity 0x6081-00 Desired velocity [1'000 rpm]
    maxon.sendProfileVelocity(node_id, profile_velocity);

    delayMicroseconds(period_us);

    // B4 Profile acceleration 0x6083-00 User-specific [10'000 rpm/s]
    maxon.sendProfileAcceleration(node_id, profile_accel);

    delayMicroseconds(period_us);

    // B5 Profile deceleration 0x6084-00 User-specific [10'000 rpm/s]
    maxon.sendProfileDeceleration(node_id, profile_decel);

    delayMicroseconds(period_us);

    // B6 Quick stop deceleration 0x6085-00 User-specific [10'000 rpm/s]

    // B7 Motion profile type 0x6086-00 User-specific [0]

    // C1 Controlword (Shutdown) 0x6040-00 0x0006
    maxon.sendControlWordShutdown(node_id);

    delayMicroseconds(period_us);

    // C2 Controlword (Switch on & Enable) 0x6040-00 0x000F
    maxon.sendControlWordSwitchOnAndEnable(node_id);

    delayMicroseconds(period_us);

    // D Target position 0x607A-00 Desired position [inc]　ここをループに持っていく、ループの中でfor文を分ける（後で）
    //target_position = 40000;
    //maxon.sendTargetPosition(node_id, target_position);

    // E Controlword (absolute position) 0x6040-00 0x001F

    // or Controlword (absolute position, start immediately) 0x6040-00 0x003F
    //maxon.sendControlWordAbsolutePositionImmediately(node_id);

    // or Controlword (relative position, start immediately) 0x6040-00 0x007F
    // maxon.sendControlWordRelativePositionImmediately(node_id);

    // or Controlword (relative position) 0x6040-00 0x005F

    // F Controlword (New Position) 0x6040-00 0x000F (toggle “New Position”)
    //maxon.sendControlWordNewPosition(node_id);
    //
    //delayMicroseconds(period_us);
    //
    //target_position = 0;
    //maxon.sendTargetPosition(node_id, target_position);
    //maxon.sendControlWordAbsolutePositionImmediately(node_id);
    //maxon.sendControlWordNewPosition(node_id);
  }
}

void moveActuatorsTo(int32_t position) {
  unsigned int period_us = 100;

  for (int node_id = node_id_min; node_id <= node_id_max; node_id++) {
    maxon.sendTargetPosition(node_id, position);
    delayMicroseconds(period_us);

    maxon.sendControlWordAbsolutePositionImmediately(node_id);
    // maxon.sendControlWordAbsolutePosition(node_id);
    delayMicroseconds(period_us);
  }

  for (int node_id = node_id_min; node_id <= node_id_max; node_id++) {
    maxon.sendControlWordNewPosition(node_id);
    delayMicroseconds(period_us);
  }
}

void loop() {
  unsigned long period_ms = 500;

  if (digitalRead(SWITCH_PIN)) {
    target_position = 0;
    moveActuatorsTo(target_position);
  } else {
    target_position = 40000;
    moveActuatorsTo(target_position);

    delay(period_ms);

    //target_position = 0;
    //moveActuatorsTo(target_position);
//
    //delay(period_ms);
  }
}
