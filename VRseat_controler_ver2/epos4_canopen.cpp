#include "epos4_canopen.h"

#define ONLINE (1)
#define DEBUG_PRINT (1)

Epos4Canopen::Epos4Canopen(mcp2515_can* mcp_can, bool debug_print)
{
  debug_print_ = debug_print;
  mcp_can_ = mcp_can;
  init_result_ = CAN_OK;
  for (uint32_t i = 0; i < CAN_MAX_DATA_FIELD_LENGTH; i++) {
    rcv_data_field_[i] = 0;
  }
}

Epos4Canopen::~Epos4Canopen() {
  // delete[] mode_;
}

void Epos4Canopen::begin() {
  initModule();
  if(debug_print_) {
    if (init_result_ == CAN_OK) {
      Serial.println("CAN OK");
    } else {
      Serial.println("CAN NG");
    }
  }

  if (init_result_ == CAN_OK) {
    // 受信バッファ0のマスク・フィルタ設定
    // setMask(CAN_RXB0_MASK, CAN_NORMAL_DATA_FLAME, CAN_NORMAL_ID_MASK_DATA);
    // setFilter(CAN_RXB0_FILTER0, CAN_NORMAL_DATA_FLAME, CAN_NORMAL_ID_CONTROLLER);

    // 受信バッファ1のマスク・フィルタ設定
    // setMask(CAN_RXB1_MASK, CAN_NORMAL_DATA_FLAME, CAN_NORMAL_ID_MASK_DATA);
    // setFilter(CAN_RXB1_FILTER0, CAN_NORMAL_DATA_FLAME, CAN_NORMAL_ID_CONTROLLER);

    // データ受信時の割り込み設定
    //attachInterrupt(digitalPinToInterrupt(CAN_RECEIVE_INT_PIN), readBuffer, LOW);
  }
}

void Epos4Canopen::initModule() {
  int count = 0;

  while (mcp_can_->begin(CAN_1000KBPS) != CAN_OK) {
    if (CAN_RETRY <= count) {
      init_result_ = CAN_FAILINIT;
      break;
    }
    count = count + 1;
    delay(CAN_INIT_RETRY_PERIOD_MS);
    if(debug_print_) {
      Serial.print("Retrying mcp_can begin. count=");
      Serial.println(count);
    }
  }
}

void Epos4Canopen::clearFault(uint8_t node_id) {
  uint8_t ret;
  uint32_t data;

  // ret = sendAndReceive(node_id, WRITE, 0x60, 0x40, 0x00, 0x08, &data);
  // if (ret != CAN_OK) return ret;

  // ret = sendAndReceive(node_id, WRITE, 0x10, 0x03, 0x00, 0, &data);
  // return ret;
}

void Epos4Canopen::setMask(uint8_t mask_no, uint8_t frame, uint32_t data) {
  if (MCP2515_OK == init_result_) {
    int count = 0;

    while (MCP2515_OK != mcp_can_->init_Mask(mask_no, frame, data)) {
      if (CAN_RETRY <= count) {
        break;
      }
      count = count + 1;
    }
  }
}

void Epos4Canopen::setFilter(uint8_t filter_no, uint8_t frame, uint32_t node_id) {
  if (MCP2515_OK == init_result_) {
    int count = 0;

    while (MCP2515_OK != mcp_can_->init_Filt(filter_no, frame, node_id)) {
      if (CAN_RETRY <= count) {
        break;
      }
      count = count + 1;
    }
  }
}

void Epos4Canopen::readSdo(uint8_t node_id, uint16_t index, uint8_t sub_index) {
  const uint32_t can_id = COB_SDO_RX | node_id;
  uint8_t buffer[8];

  buffer[0] = CCS_READ;
  buffer[1] = static_cast<uint8_t>(index & 0x00FF);
  buffer[2] = static_cast<uint8_t>((index & 0xFF00) >> 8);
  buffer[3] = sub_index;
  buffer[4] = 0;
  buffer[5] = 0;
  buffer[6] = 0;
  buffer[7] = 0;

  sendBuffer(can_id, 8, buffer);
}

void Epos4Canopen::writeSdo(uint8_t node_id, uint16_t index, uint8_t sub_index, uint8_t length, uint32_t data) {
  const uint32_t can_id = COB_SDO_RX | node_id;
  uint8_t buffer[8];

  buffer[0] = CCS_WRITE | (4 - length) << 2 | 0x03;
  buffer[1] = static_cast<uint8_t>(index & 0x00FF);
  buffer[2] = static_cast<uint8_t>((index & 0xFF00) >> 8);
  buffer[3] = sub_index;
  buffer[4] = static_cast<uint8_t>(data & 0x000000FF);
  buffer[5] = static_cast<uint8_t>((data & 0x0000FF00) >> 8);
  buffer[6] = static_cast<uint8_t>((data & 0x00FF0000) >> 16);
  buffer[7] = static_cast<uint8_t>((data & 0xFF000000) >> 24);

  sendBuffer(can_id, 8, buffer);
}

void Epos4Canopen::sendBuffer(uint32_t can_id, uint8_t length, uint8_t* buffer) {
  if(debug_print_) {
    Serial.print("can_id: ");
    Serial.print(can_id);
    Serial.print(", length: ");
    Serial.print(length);
    Serial.print(", buffer:");
    for (int i = 0; i < length; i++) {
      Serial.print(" ");
      Serial.print(buffer[i], HEX);
    }
    Serial.println("");
  }

  noInterrupts();
  mcp_can_->sendMsgBuf(can_id, CAN_NORMAL_DATA_FLAME, length, buffer);
  interrupts();
}

void Epos4Canopen::sendNmt(uint8_t node_id, uint8_t command) {
  const uint8_t length = 2;
  uint8_t buffer[length] = {};

  buffer[0] = command;  // NMT COMMAND
  buffer[1] = node_id;  // NODE_ID
  sendBuffer(COB_NMT, length, buffer);
}

void Epos4Canopen::setPdoParameter(uint8_t node_id, int pdo_type, uint8_t pdo_no, uint8_t sub_index, uint8_t length, uint32_t data) {
  uint16_t index;

  if (RPDO == pdo_type) {
    if (1 == pdo_no) index = INDEX_RPDO1_PARAM;
    else if (2 == pdo_no) index = INDEX_RPDO2_PARAM;
    else if (3 == pdo_no) index = INDEX_RPDO3_PARAM;
    else if (4 == pdo_no) index = INDEX_RPDO4_PARAM;
  } else {
    if (1 == pdo_no) index = INDEX_TPDO1_PARAM;
    else if (2 == pdo_no) index = INDEX_TPDO2_PARAM;
    else if (3 == pdo_no) index = INDEX_TPDO3_PARAM;
    else if (4 == pdo_no) index = INDEX_TPDO4_PARAM;
  }

  writeSdo(node_id, index, sub_index, length, data);
}

void Epos4Canopen::setPdoCobId(uint8_t node_id, int pdo_type, uint8_t pdo_no, bool not_valid, bool no_rtr) {
  uint8_t sub_index = 0x01;
  uint8_t length = 4;
  uint32_t data = 0;

  if (not_valid) {
    data |= 1L << 31;
  }

  if (no_rtr) {
    data |= 1L << 30;
  }

  if (RPDO == pdo_type) {
    if (1 == pdo_no) data |= COB_PDO1_RX;
    else if (2 == pdo_no) data |= COB_PDO2_RX;
    else if (3 == pdo_no) data |= COB_PDO3_RX;
    else if (4 == pdo_no) data |= COB_PDO4_RX;
  } else {
    if (1 == pdo_no) data |= COB_PDO1_TX;
    else if (2 == pdo_no) data |= COB_PDO2_TX;
    else if (3 == pdo_no) data |= COB_PDO3_TX;
    else if (4 == pdo_no) data |= COB_PDO4_TX;
  }

  data |= node_id;

  setPdoParameter(node_id, pdo_type, pdo_no, sub_index, length, data);
}

void Epos4Canopen::setPdoTransmissionType(uint8_t node_id, int pdo_type, uint8_t pdo_no, uint8_t type) {
  uint8_t sub_index = SUB_TPDO_TRANSMISSION_TYPE;
  uint8_t length = 1;
  uint32_t data = static_cast<uint32_t>(type);
  setPdoParameter(node_id, pdo_type, pdo_no, sub_index, length, data);
}

void Epos4Canopen::setPdoTimer(uint8_t node_id, int pdo_type, uint8_t pdo_no, uint16_t timer) {
  uint8_t sub_index = SUB_TPDO_EVENT_TIMER;
  uint8_t length = 2;
  uint32_t data = static_cast<uint32_t>(timer);

  setPdoParameter(node_id, pdo_type, pdo_no, sub_index, length, data);
}

void Epos4Canopen::setPdoMapping(uint8_t node_id, int pdo_type, uint8_t pdo_no, uint8_t sub_index, uint8_t length, uint32_t data) {
  uint16_t index;

  if (RPDO == pdo_type) {
    if (1 == pdo_no) index = INDEX_RPDO1_MAP;
    else if (2 == pdo_no) index = INDEX_RPDO2_MAP;
    else if (3 == pdo_no) index = INDEX_RPDO3_MAP;
    else if (4 == pdo_no) index = INDEX_RPDO4_MAP;
  } else {
    if (1 == pdo_no) index = INDEX_TPDO1_MAP;
    else if (2 == pdo_no) index = INDEX_TPDO2_MAP;
    else if (3 == pdo_no) index = INDEX_TPDO3_MAP;
    else if (4 == pdo_no) index = INDEX_TPDO4_MAP;
  }

  writeSdo(node_id, index, sub_index, length, data);
}

void Epos4Canopen::setPdoNumOfEntries(uint8_t node_id, int pdo_type, uint8_t pdo_no, uint8_t num) {
  uint8_t sub_index = SUB_TPDO_NUM_OF_ENTRIES;
  uint8_t length = 1;
  uint32_t data = static_cast<uint32_t>(num);

  setPdoMapping(node_id, pdo_type, pdo_no, sub_index, length, data);
}

void Epos4Canopen::setPdoMappingEntry(uint8_t node_id, int pdo_type, uint8_t pdo_no, uint8_t num, uint16_t index, uint8_t sub_index, uint8_t length) {
  uint8_t arg_sub_index = num;
  uint8_t arg_length = 4;
  uint32_t data = 0;
  data |= static_cast<uint32_t>(index) << 16;
  data |= sub_index << 8;
  data |= length;

  setPdoMapping(node_id, pdo_type, pdo_no, arg_sub_index, arg_length, data);
}

void Epos4Canopen::sendNominalCurrent(uint8_t node_id, uint32_t parameter) {
  if(debug_print_) {
    Serial.print("sendNominalCurrent ");
    Serial.println(parameter);
  }

  uint16_t index = INDEX_MOTOR_DATA;
  uint8_t sub_index = SUB_NOMINAL_CURRENT;

  writeSdo(node_id, index, sub_index, 4, parameter);
}

void Epos4Canopen::sendTorqueConstant(uint8_t node_id, uint32_t parameter) {
  if(debug_print_) {
    Serial.print("sendTorqueConstant ");
    Serial.println(parameter);
  }

  uint16_t index = INDEX_MOTOR_DATA;
  uint8_t sub_index = SUB_TORQUE_CONSTANT;

  writeSdo(node_id, index, sub_index, 4, parameter);
}

void Epos4Canopen::sendControlWord(uint8_t node_id, uint16_t word) {
  uint16_t index = INDEX_CONTROL_WORD;
  uint8_t sub_index = 0x00;
  uint32_t data = static_cast<uint32_t>(word);
  writeSdo(node_id, index, sub_index, 2, data);
}

void Epos4Canopen::sendControlWordShutdown(uint8_t node_id) {
  if(debug_print_) Serial.println("sendControlWordShutdown");
  uint16_t word = 0;
  word |= CONTROL_WORD_READY;
  sendControlWord(node_id, word);
}

void Epos4Canopen::sendControlWordSwitchOnAndEnable(uint8_t node_id) {
  if(debug_print_) Serial.println("sendControlWordSwitchOnAndEnable");
  uint16_t word = 0;
  word |= CONTROL_WORD_ENABLE;
  sendControlWord(node_id, word);
}

void Epos4Canopen::sendControlWordAbsolutePositionImmediately(uint8_t node_id) {
  if(debug_print_) Serial.println("sendControlWordAbsolutePositionImmediately");
  uint16_t word = 0;
  word |= CONTROL_WORD_POSITION_ABS_IM;
  sendControlWord(node_id, word);
}

void Epos4Canopen::sendControlWordAbsolutePosition(uint8_t node_id) {
  if(debug_print_) Serial.println("sendControlWordAbsolutePosition");
  uint16_t word = 0;
  word |= CONTROL_WORD_POSITION_ABS;
  sendControlWord(node_id, word);
}

void Epos4Canopen::sendControlWordRelativePositionImmediately(uint8_t node_id) {
  if(debug_print_) Serial.println("sendControlWordRelativePositionImmediately");
  uint16_t word = 0;
  word |= CONTROL_WORD_POSITION_REL_IM;
  sendControlWord(node_id, word);
}

void Epos4Canopen::sendControlWordRelativePosition(uint8_t node_id) {
  if(debug_print_) Serial.println("sendControlWordRelativePosition");
  uint16_t word = 0;
  word |= CONTROL_WORD_POSITION_REL;
  sendControlWord(node_id, word);
}

void Epos4Canopen::sendControlWordNewPosition(uint8_t node_id) {
  if(debug_print_) Serial.println("sendControlWordNewPosition");
  uint16_t word = 0;
  word |= CONTROL_WORD_ENABLE;
  sendControlWord(node_id, word);
}

void Epos4Canopen::sendControlWordFaultReset(uint8_t node_id) {
  if(debug_print_) Serial.println("sendControlWordFaultReset");
  uint16_t word = 0;
  word |= CONTROL_WORD_FAULT_REST;
  sendControlWord(node_id, word);
}

void Epos4Canopen::sendControlWordSwitchOn(uint8_t node_id) {
  if(debug_print_) Serial.println("sendControlWordSwitchOn");
  uint16_t word = 0;
  word |= CONTROL_WORD_SWITCH_ON;
  sendControlWord(node_id, word);
}

void Epos4Canopen::sendControlWordPositionSet(uint8_t node_id) {
  if(debug_print_) Serial.println("sendControlWordPositionSet");
  uint16_t word = 0;
  word |= CONTROL_WORD_POSITION_SET;
  sendControlWord(node_id, word);
}

void Epos4Canopen::getStatusWord(uint8_t node_id) {
  if(debug_print_) Serial.println("getStatusWord");
  uint16_t index = INDEX_STATUS_WORD;
  uint8_t sub_index = 0x00;
  readSdo(node_id, index, sub_index);
}

void Epos4Canopen::sendModesOfOperation(uint8_t node_id, uint8_t mode) {
  uint16_t index = INDEX_MODES_OF_OPERATION;
  uint8_t sub_index = 0x00;
  uint32_t data = static_cast<uint32_t>(mode);
  writeSdo(node_id, index, sub_index, 1, data);
}

void Epos4Canopen::sendModesOfOperationPPM(uint8_t node_id) {
  if(debug_print_) Serial.println("sendModesOfOperationPPM");
  sendModesOfOperation(node_id, MODE_PROFILE_POSITION);
}

void Epos4Canopen::sendModesOfOperationPVM(uint8_t node_id) {
  if(debug_print_) Serial.println("sendModesOfOperationPVM");
  sendModesOfOperation(node_id, MODE_PROFILE_VELOCITY);
}

void Epos4Canopen::sendModesOfOperationHMM(uint8_t node_id) {
  if(debug_print_) Serial.println("sendModesOfOperationHMM");
  sendModesOfOperation(node_id, MODE_HOMING);
}

void Epos4Canopen::sendModesOfOperationCSP(uint8_t node_id) {
  if(debug_print_) Serial.println("sendModesOfOperationCSP");
  sendModesOfOperation(node_id, MODE_CYCLIC_SYNCHRONOUS_POSITION);
}

void Epos4Canopen::sendModesOfOperationCSV(uint8_t node_id) {
  if(debug_print_) Serial.println("sendModesOfOperationCSV");
  sendModesOfOperation(node_id, MODE_CYCLIC_SYNCHRONOUS_VELOCITY);
}

void Epos4Canopen::sendModesOfOperationCST(uint8_t node_id) {
  if(debug_print_) Serial.println("sendModesOfOperationCST");
  sendModesOfOperation(node_id, MODE_CYCLIC_SYNCHRONOUS_TORQUE);
}

void Epos4Canopen::sendFollowingErrorWindow(uint8_t node_id, uint32_t parameter) {
  if(debug_print_) {
    Serial.print("sendFollowingErrorWindow ");
    Serial.println(parameter);
  }
  uint16_t index = INDEX_FOLLOWING_ERROR_WINDOW;
  uint8_t sub_index = 0x00;
  writeSdo(node_id, index, sub_index, 4, parameter);
}

void Epos4Canopen::sendTargetPosition(uint8_t node_id, int32_t parameter) {
  if(debug_print_) {
    Serial.print("sendTargetPosition ");
    Serial.println(parameter);
  }
  uint16_t index = INDEX_TARGET_POSITION;
  uint8_t sub_index = 0x00;
  uint32_t data = static_cast<uint32_t>(parameter);
  writeSdo(node_id, index, sub_index, 4, data);
}

void Epos4Canopen::sendMaxProfileVelocity(uint8_t node_id, uint32_t parameter) {
  if(debug_print_) {
    Serial.print("sendMaxProfileVelocity ");
    Serial.println(parameter);
  }
  uint16_t index = INDEX_MAX_PROFILE_VELOCITY;
  uint8_t sub_index = 0x00;
  writeSdo(node_id, index, sub_index, 4, parameter);
}

void Epos4Canopen::sendMaxMotorSpeed(uint8_t node_id, uint32_t parameter) {
  if(debug_print_) {
    Serial.print("sendMaxMotorSpeed ");
    Serial.println(parameter);
  }
  uint16_t index = INDEX_MAX_MOTOR_SPEED;
  uint8_t sub_index = 0x00;
  writeSdo(node_id, index, sub_index, 4, parameter);
}

void Epos4Canopen::sendProfileVelocity(uint8_t node_id, uint32_t parameter) {
  if(debug_print_) {
    Serial.print("sendProfileVelocity ");
    Serial.println(parameter);
  }
  uint16_t index = INDEX_PROFILE_VELOCITY;
  uint8_t sub_index = 0x00;
  writeSdo(node_id, index, sub_index, 4, parameter);
}

void Epos4Canopen::sendProfileAcceleration(uint8_t node_id, uint32_t parameter) {
  if(debug_print_) {
    Serial.print("sendProfileAcceleration ");
    Serial.println(parameter);
  }
  uint16_t index = INDEX_PROFILE_ACCELERATION;
  uint8_t sub_index = 0x00;
  writeSdo(node_id, index, sub_index, 4, parameter);
}

void Epos4Canopen::sendProfileDeceleration(uint8_t node_id, uint32_t parameter) {
  if(debug_print_) {
    Serial.print("sendProfileDeceleration ");
    Serial.println(parameter);
  }
  uint16_t index = INDEX_PROFILE_DECELERATION;
  uint8_t sub_index = 0x00;
  writeSdo(node_id, index, sub_index, 4, parameter);
}

void Epos4Canopen::sendQuickStopDeceleration(uint8_t node_id, uint32_t parameter) {
  if(debug_print_) {
    Serial.print("sendQuickStopDeceleration ");
    Serial.println(parameter);
  }
  uint16_t index = INDEX_QUICK_STOP_DECELERATION;
  uint8_t sub_index = 0x00;
  writeSdo(node_id, index, sub_index, 4, parameter);
}

void Epos4Canopen::sendTargetVelocity(uint8_t node_id, int32_t parameter) {
  if(debug_print_) {
    Serial.print("sendTargetVelocity ");
    Serial.println(parameter);
  }
  uint16_t index = INDEX_TARGET_VELOCITY;
  uint8_t sub_index = 0x00;
  uint32_t data = static_cast<uint32_t>(parameter);
  writeSdo(node_id, index, sub_index, 4, data);
}

void Epos4Canopen::sendTargetTorque(uint8_t node_id, int16_t parameter) {
  if(debug_print_) {
    Serial.print("sendTargetTorque ");
    Serial.println(parameter);
  }
  uint16_t index = INDEX_TARGET_TORQUE;
  uint8_t sub_index = 0x00;
  uint32_t data = static_cast<uint32_t>(parameter);
  writeSdo(node_id, index, sub_index, 2, data);
}

void Epos4Canopen::getVelocityActualValue(uint8_t node_id) {
  if(debug_print_) Serial.println("getVelocityActualValue");
  uint16_t index = INDEX_VELOCITY_ACTUAL_VALUE;
  uint8_t sub_index = 0x00;
  readSdo(node_id, index, sub_index);
}

void Epos4Canopen::sendMotorRatedTorque(uint8_t node_id, uint32_t parameter) {
  if(debug_print_) {
    Serial.print("sendMotorRatedTorque ");
    Serial.println(parameter);
  }
  uint16_t index = INDEX_MOTOR_RATED_TORQUE;
  uint8_t sub_index = 0x00;
  writeSdo(node_id, index, sub_index, 4, parameter);
}

void Epos4Canopen::sendTorqueOffset(uint8_t node_id, int16_t parameter) {
  if(debug_print_) {
    Serial.print("sendTorqueOffset ");
    Serial.println(parameter);
  }
  uint16_t index = INDEX_TORQUE_OFFSET;
  uint8_t sub_index = 0x00;
  uint32_t data = static_cast<uint32_t>(parameter);
  writeSdo(node_id, index, sub_index, 2, data);
}

void Epos4Canopen::readBuffer() {
  uint32_t long_data_id_;

  if (CAN_OK == init_result_) {
    if (CAN_MSGAVAIL == mcp_can_->checkReceive()) {
      rcv_ret_ = mcp_can_->readMsgBufID(&long_data_id_, &rcv_data_field_length_, rcv_data_field_);
      rcv_data_id_ = static_cast<uint16_t>(long_data_id_ & 0x0000FFFF);
    }
  }
}

uint8_t Epos4Canopen::checkReceive() {
  return mcp_can_->checkReceive();
}

uint8_t Epos4Canopen::getLastError() const {
  return rcv_ret_;
}

uint16_t Epos4Canopen::getReceivedDataID() const {
  return rcv_data_id_;
}

uint16_t Epos4Canopen::getReceivedDataIDMasked() const {
  return rcv_data_id_ & static_cast<uint16_t>(CAN_NORMAL_ID_MASK_DATA);
}

uint16_t Epos4Canopen::getReceivedDataType() const {
  return rcv_data_id_ & ~(static_cast<uint16_t>(CAN_NORMAL_ID_MASK_DATA));
}

uint8_t Epos4Canopen::getReceivedDataLength() const {
  return rcv_data_field_length_;
}

uint8_t Epos4Canopen::getReceivedData(uint8_t num) const {
  if (num <= rcv_data_field_length_)
    return rcv_data_field_[num];
  else
    return 0x00;
}

void Epos4Canopen::copyReceivedDataBuffer(uint8_t* buffer) const {
  memcpy(buffer, rcv_data_field_, sizeof(uint8_t) * CAN_MAX_DATA_FIELD_LENGTH);
  return;
}
