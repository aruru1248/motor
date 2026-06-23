/*
 * maxon_velocity_control.ino
 * Tomoyuki Takahata
 * 2025/12/2
 */

#include "epos4_canopen.h"

const bool DEBUG_PRINT = false;

const int SPI_CS_PIN = 9;
const int CAN_INT_PIN = 2;

uint8_t node_id_min = 1;
uint8_t node_id_max = 6;

//uint8_t node_id = 1;
const uint32_t max_profile_velocity = 10000;  // モータの仕様書から読む
//const uint32_t profile_accel = 180600;           //rpm/s
//const uint32_t profile_decel = 180600;
const uint32_t profile_accel = 225000;
const uint32_t profile_decel = 225000;
const uint32_t quick_decel = 200;

int16_t target_velocity = 500;
unsigned int period_us = 1000;

mcp2515_can can_module(SPI_CS_PIN);  // Set CS pin
Epos4Canopen maxon(&can_module, DEBUG_PRINT);

void setup() {
  Serial.begin(9600);
  Serial.println("Start");

  // Start CAN module
  maxon.begin();
  for (int node_id = node_id_min; node_id <= node_id_max; node_id++) {
    // A Modes of operation 0x6060-00 0x03 (Profile Velocity Mode)
    maxon.sendModesOfOperationPVM(node_id);

    // B1 Max profile velocity 0x607F-00 Motor-specific [50'000 rpm]
    maxon.sendMaxProfileVelocity(node_id, max_profile_velocity);

    // B2 Profile acceleration 0x6083-00 User-specific [10'000 rpm/s]
    maxon.sendProfileAcceleration(node_id, profile_accel);

    // B3 Profile deceleration 0x6084-00 User-specific [10'000 rpm/s]
    maxon.sendProfileDeceleration(node_id, profile_decel);

    // B4 Quick stop deceleration 0x6085-00 User-specific [10'000 rpm/s]
    maxon.sendQuickStopDeceleration(node_id, quick_decel);

    // B5 Motion profile type 0x6086-00 User-specific [0]

    // C1 Controlword (Shutdown) 0x6040-00 0x0006
    maxon.sendControlWordShutdown(node_id);

    // C2 Controlword (Switch on & Enable) 0x6040-00 0x000F
    maxon.sendControlWordSwitchOnAndEnable(node_id);

    // maxon.getStatusWord(node_id);
  }

  // target_velocity = 9450;
  target_velocity = -9450;
  moveActuatorsToVelocity(target_velocity);

  unsigned long period_ms = 100;
  delay(period_ms);

  target_velocity = 0;
  moveActuatorsToVelocity(target_velocity);

}

void moveActuatorsToVelocity(int16_t target_velocity) {
  //unsigned int period_us = 100;

  for (int node_id = node_id_min; node_id <= node_id_max; node_id++) {
    // D Target velocity 0x60FF-00 Desired velocity [rpm]
    maxon.sendTargetVelocity(node_id, target_velocity);
  }
  // E Controlword 0x6040-00 0x000F
  for (int node_id = node_id_min; node_id <= node_id_max; node_id++) {

    maxon.sendControlWordSwitchOnAndEnable(node_id);
  }
  //delayMicroseconds(period_us);

}

void loop() {
  //-----ループ往復速度固定
  // for (int node_id = node_id_min; node_id <= node_id_max; node_id++) {
  //   // D Target velocity 0x60FF-00 Desired velocity [rpm]
  //   maxon.sendTargetVelocity(node_id, target_velocity);
  // }
  // // E Controlword 0x6040-00 0x000F
  // for (int node_id = node_id_min; node_id <= node_id_max; node_id++) {
  //
  //   maxon.sendControlWordSwitchOnAndEnable(node_id);
  // }
  // delayMicroseconds(period_us);
  // target_velocity *= -1;
  //-----ここまで

  //-----速度再現
  //target_velocity = -402;
  //moveActuatorsToVelocity(target_velocity);

  //   target_velocity = 9450;
  //  moveActuatorsToVelocity(target_velocity);

  //  unsigned long period_ms = 100;
  //  delay(period_ms);

  //   target_velocity = -9450;
  //  moveActuatorsToVelocity(target_velocity);
  ////
  // target_velocity = 401;
  //moveActuatorsToVelocity(target_velocity);
  //
  // target_velocity = 660;
  //moveActuatorsToVelocity(target_velocity);

  //target_velocity = 550;
  //moveActuatorsToVelocity(target_velocity);

  // target_velocity = 589;
  //moveActuatorsToVelocity(target_velocity);
  //
  // target_velocity = 727;
  //moveActuatorsToVelocity(target_velocity);

  // target_velocity = 772;
  //moveActuatorsToVelocity(target_velocity);

  // target_velocity = 577;
  //moveActuatorsToVelocity(target_velocity);
  //
  // target_velocity = 353;
  //moveActuatorsToVelocity(target_velocity);
  //
  // target_velocity = 85;
  //moveActuatorsToVelocity(target_velocity);
  //
  // target_velocity = -120;
  //moveActuatorsToVelocity(target_velocity);

  //target_velocity = -276;
  // moveActuatorsToVelocity(target_velocity);

  //  target_velocity = -464;
  // moveActuatorsToVelocity(target_velocity);
  //
  //  target_velocity = -514;
  // moveActuatorsToVelocity(target_velocity);
  //
  //target_velocity = -588;
  //moveActuatorsToVelocity(target_velocity);
  //
  //  target_velocity = -215;
  // moveActuatorsToVelocity(target_velocity);
  //
  //  target_velocity = -514;
  // moveActuatorsToVelocity(target_velocity);
  //-----ここまで

  // maxon.getVelocityActualValue(node_id);

  // while (CAN_MSGAVAIL == maxon.checkReceive()) {
  //   maxon.readBuffer();

  //   // If error, exit.
  //   Serial.print("getLastError ");
  //   Serial.println(maxon.getLastError());
  //   if (CAN_OK != maxon.getLastError())
  //     return;

  //   // If received data length is not 8, exit.
  //   Serial.print("getReceivedDataLength ");
  //   Serial.println(maxon.getReceivedDataLength());
  //   // if (8 != maxon.getReceivedDataLength())
  //   //   return;
  //   uint16_t rcv_data_id = maxon.getReceivedDataID();
  //   Serial.print("rcv_data_id ");
  //   Serial.println(rcv_data_id);

  //   uint16_t masked_id = maxon.getReceivedDataIDMasked();

  //   uint16_t type = maxon.getReceivedDataType();
  //   Serial.print("type ");
  //   Serial.println(type);

  //   uint8_t buffer[Epos4Canopen::CAN_MAX_DATA_FIELD_LENGTH];
  //   maxon.copyReceivedDataBuffer(buffer);
  //   Serial.print("buffer ");
  //   Serial.print(buffer[0]);
  //   Serial.print(" ");
  //   Serial.print(buffer[1]);
  //   Serial.print(" ");
  //   Serial.print(buffer[2]);
  //   Serial.print(" ");
  //   Serial.print(buffer[3]);
  //   Serial.print(" ");
  //   Serial.print(buffer[4]);
  //   Serial.print(" ");
  //   Serial.print(buffer[5]);
  //   Serial.print(" ");
  //   Serial.print(buffer[6]);
  //   Serial.print(" ");
  //   Serial.println(buffer[7]);

  // }
}
