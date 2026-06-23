#ifndef __EPOS4_CANOPEN_H__
#define __EPOS4_CANOPEN_H__

// #include "smartmotor.h"
// #include "canopen.h"
#include <mcp2515_can.h>

class Epos4Canopen
{
public:
  Epos4Canopen(mcp2515_can* mcp_can, bool debug_print);
  ~Epos4Canopen();
  void begin();
protected:
  void initModule();

public:
  void clearFault(uint8_t node_id);

public:
  void setMask(uint8_t mask_no, uint8_t frame, uint32_t data);
  void setFilter(uint8_t filter_no, uint8_t frame, uint32_t node_id);
  void readSdo(uint8_t node_id, uint16_t index, uint8_t sub_index);
  void writeSdo(uint8_t node_id, uint16_t index, uint8_t sub_index, uint8_t length, uint32_t data);
  void sendBuffer(uint32_t can_id, uint8_t length, uint8_t* buffer);
public:
  void sendNmt(uint8_t node_id, uint8_t command);

protected:
  void setPdoParameter(uint8_t node_id, int pdo_type, uint8_t pdo_no, uint8_t sub_index, uint8_t length, uint32_t data);
public:
  void setPdoCobId(uint8_t node_id, int pdo_type, uint8_t pdo_no, bool not_valid, bool no_rtr);
  void setPdoTransmissionType(uint8_t node_id, int pdo_type, uint8_t pdo_no, uint8_t type);
  void setPdoTimer(uint8_t node_id, int pdo_type, uint8_t pdo_no, uint16_t timer);

protected:
  void setPdoMapping(uint8_t node_id, int pdo_type, uint8_t pdo_no, uint8_t sub_index, uint8_t length, uint32_t data);
public:
  void setPdoNumOfEntries(uint8_t node_id, int pdo_type, uint8_t pdo_no, uint8_t num);
  void setPdoMappingEntry(uint8_t node_id, int pdo_type, uint8_t pdo_no, uint8_t num, uint16_t index, uint8_t sub_index, uint8_t length);

public:
  void sendNominalCurrent(uint8_t node_id, uint32_t parameter);
  void sendTorqueConstant(uint8_t node_id, uint32_t parameter);

protected:
  void sendControlWord(uint8_t node_id, uint16_t word);

public:
  void sendControlWordShutdown(uint8_t node_id);
  void sendControlWordSwitchOnAndEnable(uint8_t node_id);
  void sendControlWordAbsolutePositionImmediately(uint8_t node_id);
  void sendControlWordAbsolutePosition(uint8_t node_id);
  void sendControlWordRelativePositionImmediately(uint8_t node_id);
  void sendControlWordRelativePosition(uint8_t node_id);
  void sendControlWordNewPosition(uint8_t node_id);
  void sendControlWordFaultReset(uint8_t node_id);
  void sendControlWordSwitchOn(uint8_t node_id);
  void sendControlWordPositionSet(uint8_t node_id);

public:
  void getStatusWord(uint8_t node_id);

// protected:
  // void send(uint8_t node_id, uint8_t command, uint16_t parameter);
  void sendModesOfOperation(uint8_t node_id, uint8_t mode);

public:
  void sendModesOfOperationPPM(uint8_t node_id);
  void sendModesOfOperationPVM(uint8_t node_id);
  void sendModesOfOperationHMM(uint8_t node_id);
  void sendModesOfOperationCSP(uint8_t node_id);
  void sendModesOfOperationCSV(uint8_t node_id);
  void sendModesOfOperationCST(uint8_t node_id);

public:
  void sendFollowingErrorWindow(uint8_t node_id, uint32_t parameter);
  void sendTargetPosition(uint8_t node_id, int32_t parameter);
  void sendMaxProfileVelocity(uint8_t node_id, uint32_t parameter);
  void sendMaxMotorSpeed(uint8_t node_id, uint32_t parameter);
  void sendProfileVelocity(uint8_t node_id, uint32_t parameter);
  void sendProfileAcceleration(uint8_t node_id, uint32_t parameter);
  void sendProfileDeceleration(uint8_t node_id, uint32_t parameter);
  void sendQuickStopDeceleration(uint8_t node_id, uint32_t parameter);
  void sendTargetVelocity(uint8_t node_id, int32_t parameter);
  void sendTargetTorque(uint8_t node_id, int16_t parameter);
  void sendMotorRatedTorque(uint8_t node_id, uint32_t parameter);
  void sendTorqueOffset(uint8_t node_id, int16_t parameter);

public:
  void getVelocityActualValue(uint8_t node_id);

public:
  void readBuffer();
  uint8_t checkReceive();
  uint8_t getLastError() const;
  uint16_t getReceivedDataID() const;
  uint16_t getReceivedDataIDMasked() const;
  uint16_t getReceivedDataType() const;
  uint8_t getReceivedDataLength() const;
  uint8_t getReceivedData(uint8_t num) const;
  void copyReceivedDataBuffer(uint8_t* buffer) const;

protected:
  // Number of retries of CAN module
  static const int CAN_RETRY = 100;
  // Retry period of CAN module
  static const uint32_t CAN_INIT_RETRY_PERIOD_MS = 10;

public:
  // Data frame of CAN
  static const uint8_t CAN_NORMAL_DATA_FLAME = 0;
  // Masks for CAN receive buffer
  static const uint8_t CAN_RXB0_MASK = 0;                      // Mask for receive buffer 0
  static const uint8_t CAN_RXB1_MASK = 1;                      // Mask for receive buffer 1
  static const uint32_t CAN_NORMAL_ID_MASK_DATA = 0x0000007F;  // Can be set between 0x000 and 0x7FF
  // Filters for CAN receive buffer
  static const uint8_t CAN_RXB0_FILTER0 = 0;  // Filter 0 for receive buffer 0
  static const uint8_t CAN_RXB0_FILTER1 = 1;  // Filter 0 for receive buffer 1
  static const uint8_t CAN_RXB1_FILTER0 = 2;  // Filter 1 for receive buffer 0
  static const uint8_t CAN_RXB1_FILTER1 = 3;  // Filter 1 for receive buffer 1
  static const uint8_t CAN_RXB1_FILTER2 = 4;  // Filter 1 for receive buffer 2
  static const uint8_t CAN_RXB1_FILTER3 = 5;  // Filter 1 for receive buffer 3

public:
  enum pdo_type {
    RPDO = 0,
    TPDO
  };
protected:
  // CAN-ID (11bits) = Function code (10-7) + Node-ID (6-0)
  // Broadcast Function Code
  static const uint16_t COB_NMT = 0x000;   // B0000 << 3
  static const uint16_t COB_SYNC = 0x080;  // B0001 << 3
  static const uint16_t COB_TIME = 0x100;  // B0010 << 3
  // Peer-to-peer Function Code
  static const uint16_t COB_EMCY = 0x080;  // B0001 << 3
public:
  static const uint16_t COB_PDO1_TX = 0x180;  // B0011 << 3
  static const uint16_t COB_PDO1_RX = 0x200;  // B0100 << 3
  static const uint16_t COB_PDO2_TX = 0x280;  // B0101 << 3
  static const uint16_t COB_PDO2_RX = 0x300;  // B0110 << 3
  static const uint16_t COB_PDO3_TX = 0x380;  // B0111 << 3
  static const uint16_t COB_PDO3_RX = 0x400;  // B1000 << 3
  static const uint16_t COB_PDO4_TX = 0x480;  // B1001 << 3
  static const uint16_t COB_PDO4_RX = 0x500;  // B1010 << 3
protected:
  static const uint16_t COB_SDO_TX = 0x580;             // B1011 << 3
  static const uint16_t COB_SDO_RX = 0x600;             // B1100 << 3
  static const uint16_t COB_NMT_ERROR_CONTROL = 0x700;  // B1110 << 3

  // Client command specifier
  static const uint8_t CCS_READ = 0x40;
  static const uint8_t CCS_WRITE = 0x20;

  // Server command specifier
  static const uint8_t SCS_READ = 0x60;
  static const uint8_t SCS_WRITE = 0x20;

  // Index
  static const uint16_t INDEX_RPDO1_PARAM = 0x1400;
  static const uint16_t INDEX_RPDO2_PARAM = 0x1401;
  static const uint16_t INDEX_RPDO3_PARAM = 0x1402;
  static const uint16_t INDEX_RPDO4_PARAM = 0x1403;
  static const uint16_t INDEX_RPDO1_MAP = 0x1600;
  static const uint16_t INDEX_RPDO2_MAP = 0x1601;
  static const uint16_t INDEX_RPDO3_MAP = 0x1602;
  static const uint16_t INDEX_RPDO4_MAP = 0x1603;
  static const uint16_t INDEX_TPDO1_PARAM = 0x1800;
  static const uint16_t INDEX_TPDO2_PARAM = 0x1801;
  static const uint16_t INDEX_TPDO3_PARAM = 0x1802;
  static const uint16_t INDEX_TPDO4_PARAM = 0x1803;
  static const uint16_t INDEX_TPDO1_MAP = 0x1A00;
  static const uint16_t INDEX_TPDO2_MAP = 0x1A01;
  static const uint16_t INDEX_TPDO3_MAP = 0x1A02;
  static const uint16_t INDEX_TPDO4_MAP = 0x1A03;

public:
  static const uint16_t INDEX_MOTOR_DATA = 0x3001;                      // RW
  // These are commands defined in CiA 402.
  // Note that motor specific command must be defined in each motor's class.
  static const uint16_t INDEX_CONTROL_WORD = 0x6040;                    // RW uint16
  static const uint16_t INDEX_STATUS_WORD = 0x6041;                     // R  uint16
  static const uint16_t INDEX_MODES_OF_OPERATION = 0x6060;              // RW int8
  static const uint16_t INDEX_MODES_OF_OPERATION_DISPLAY = 0x6061;      // R  int8
  static const uint16_t INDEX_POSITION_DEMAND_VALUE = 0x6062;           // R  int32
  // static const uint16_t INDEX_POSITION_ACTUAL_INTERNAL_VALUE = 0x6063;  // R
  static const uint16_t INDEX_POSITION_ACTUAL_VALUE = 0x6064;           // R  int 32
  static const uint16_t INDEX_FOLLOWING_ERROR_WINDOW = 0x6065;          // RW uint32
  static const uint16_t INDEX_FOLLOWING_ERROR_TIME_OUT = 0x6066;        // RW uint16
  static const uint16_t INDEX_VELOCITY_DEMAND_VALUE = 0x606B;           // R  int32
  static const uint16_t INDEX_VELOCITY_ACTUAL_VALUE = 0x606C;           // R  int32
  static const uint16_t INDEX_TARGET_TORQUE = 0x6071;                   // RW int16
  // static const uint16_t INDEX_TORQUE_DEMAND_VALUE = 0x6074;             // R
  static const uint16_t INDEX_MOTOR_RATED_TORQUE = 0x6076;              // RW uint32
  static const uint16_t INDEX_TORQUE_ACTUAL = 0x6077;                   // R  int16
  static const uint16_t INDEX_TARGET_POSITION = 0x607A;                 // RW int32
  static const uint16_t INDEX_MAX_PROFILE_VELOCITY = 0x607F;            // RW uint32
  static const uint16_t INDEX_MAX_MOTOR_SPEED = 0x6080;                 // RW uint32
  static const uint16_t INDEX_PROFILE_VELOCITY = 0x6081;                // RW uint32
  static const uint16_t INDEX_PROFILE_ACCELERATION = 0x6083;            // RW uint32
  static const uint16_t INDEX_PROFILE_DECELERATION = 0x6084;            // RW uint32
  static const uint16_t INDEX_QUICK_STOP_DECELERATION = 0x6085;         // RW uint32
  static const uint16_t INDEX_FOLLOWING_ERROR_ACTUAL_VALUE = 0x60F4;    // R  int32
  // static const uint16_t INDEX_POSITION_CONTROL_PARAMETER_SET = 0x60FB;  // RW (or R)
  static const uint16_t INDEX_TARGET_VELOCITY = 0x60FF;                 // RW int32

  // Sub-index
protected:
  static const uint8_t SUB_TPDO_COB_ID = 0x01;
  static const uint8_t SUB_TPDO_TRANSMISSION_TYPE = 0x02;
  static const uint8_t SUB_TPDO_INHIBIT_TIME = 0x03;
  static const uint8_t SUB_TPDO_EVENT_TIMER = 0x05;
  static const uint8_t SUB_TPDO_NUM_OF_ENTRIES = 0x00;

  // Sub-index for motor data
  static const uint8_t SUB_NOMINAL_CURRENT = 0x01;  // RW
  static const uint8_t SUB_TORQUE_CONSTANT = 0x05;  // RW

  // Sub-index for position control parameters
  static const uint8_t SUB_PCPARAM_KP = 0x01;   // RW proportional gain
  static const uint8_t SUB_PCPARAM_KI = 0x02;   // RW integral gain
  static const uint8_t SUB_PCPARAM_KL = 0x03;   // RW integral limit
  static const uint8_t SUB_PCPARAM_KD = 0x04;   // RW derivative gain
  static const uint8_t SUB_PCPARAM_KS = 0x05;   // RW derivative damping sampling rate
  static const uint8_t SUB_PCPARAM_KV = 0x06;   // RW velocity feedforward gain
  static const uint8_t SUB_PCPARAM_KA = 0x07;   // RW acceleration feedforward gain
  static const uint8_t SUB_PCPARAM_KG = 0x08;   // RW gravitational offset
  static const uint8_t SUB_PCPARAM_PLC = 0x0A;  // RW position loop control

public:
  // Node-id for NMT
  static const uint8_t NODE_ID_BROADCAST = 0x00;

  // NMT control command
  static const uint8_t NMT_COMMAND_OPERATIONAL = 0x01;
  static const uint8_t NMT_COMMAND_STOPPED = 0x02;
  static const uint8_t NMT_COMMAND_PRE_OPERATIONAL = 0x80;
  static const uint8_t NMT_COMMAND_RESET_APPLICATION = 0x81;
  static const uint8_t NMT_COMMAND_RESET_COMMUNICATION = 0x82;

protected:
  // Control word
  static const uint16_t CONTROL_WORD_FAULT_REST = 0x0080;
  static const uint16_t CONTROL_WORD_READY = 0x0006;
  static const uint16_t CONTROL_WORD_SWITCH_ON = 0x0007;
  static const uint16_t CONTROL_WORD_ENABLE = 0x000F;
  static const uint16_t CONTROL_WORD_POSITION_ABS = 0x001F;
  static const uint16_t CONTROL_WORD_POSITION_SET = 0x002F;
  static const uint16_t CONTROL_WORD_POSITION_ABS_IM = 0x003F;
  static const uint16_t CONTROL_WORD_POSITION_REL = 0x005F;
  static const uint16_t CONTROL_WORD_POSITION_REL_IM = 0x007F;

// public:
  // Modes of operation
  static const uint8_t MODE_PROFILE_POSITION = 0x01;             // PPM
  static const uint8_t MODE_PROFILE_VELOCITY = 0x03;             // PVM
  static const uint8_t MODE_HOMING = 0x06;                       // HMM
  static const uint8_t MODE_CYCLIC_SYNCHRONOUS_POSITION = 0x08;  // CSP
  static const uint8_t MODE_CYCLIC_SYNCHRONOUS_VELOCITY = 0x09;  // CSV
  static const uint8_t MODE_CYCLIC_SYNCHRONOUS_TORQUE = 0x0A;    // CST

public:
  // Max number of bytes of received data
  static const uint8_t CAN_MAX_DATA_FIELD_LENGTH = 8;


protected:
  mcp2515_can* mcp_can_;
  uint8_t init_result_;
  uint8_t mode_;
  bool debug_print_;

protected:
  // Results of readBuffer
  uint8_t rcv_ret_;
  uint16_t rcv_data_id_;
  uint8_t rcv_data_field_length_;
  uint8_t rcv_data_field_[CAN_MAX_DATA_FIELD_LENGTH];

  static const uint16_t INDEX_TORQUE_OFFSET = 0x60B2;


};

#endif