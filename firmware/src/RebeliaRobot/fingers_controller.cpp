
/*
Rebelia-Hand-Firmware is the control software for the Rebelia Hand, an Active Prosthetic Hand device (see https://www.robotgarage.org).

The Copyright Notice
Copyright (C)  2023 Vittorio Lumare

The License Notices
    This file is part of Rebelia-Hand-Firmware.

    Rebelia-Hand-Firmware is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.

    Rebelia-Hand-Firmware is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.

    You should have received a copy of the GNU General Public License along with Rebelia-Hand-Firmware. If not, see <https://www.gnu.org/licenses/>. 
*/

#include "fingers_controller.h"

using namespace std::placeholders;

FingersController::GraspType FingersController::getGraspTypeByString(const String& cmd_string) {

  String cmd = cmd_string.substring(0, cmd_string.indexOf("\r\n"));

  if (cmd.substring(0, 5) == "POWER") {
    return FingersController::GraspType::POWER;
  } else if (cmd.substring(0, 3) == "BAR") {
    return FingersController::GraspType::BAR;
  } else if (cmd.substring(0, 6) == "MONKEY") {
    return FingersController::GraspType::MONKEY;
  } else if (cmd.substring(0, 6) == "PINCH1") {
    return FingersController::GraspType::PINCH1;
  } else if (cmd.substring(0, 6) == "PINCH2") {
    return FingersController::GraspType::PINCH2;
  }

  return FingersController::GraspType::_MAX;
}

String FingersController::getGraspStringByType(FingersController::GraspType type) {

  String text;

  switch (type) {
    case FingersController::GraspType::POWER:
      text = "POWER";
      break;
    case FingersController::GraspType::BAR:
      text = "BAR";
      break;
    case FingersController::GraspType::MONKEY:
      text = "MONKEY";
      break;
    case FingersController::GraspType::PINCH1:
      text = "PINCH1";
      break;
    case FingersController::GraspType::PINCH2:
      text = "PINCH2";
      break;
    case FingersController::GraspType::_MAX:
      text = "INVALID_COMMAND";
      break;
  }

  return text;
}

void FingersController::enableTorque(u8 ID, bool enable) {
  st.EnableTorque(ID, enable);
}

FingersController::FingersController(Stream* output)
  : SerialBT(output) {
  Serial1.begin(1000000, SERIAL_8N1, S_RXD, S_TXD);
  st.pSerial = &Serial1;
  // Read timeout in ms (SCServo default 100). A servo answers in < 1 ms at 1 Mbps, so 10 ms is ample;
  // with 100 ms every missed reply (e.g. a voltage dip when the motors start) froze the loop for 100 ms.
  st.IOTimeOut = 10;
  while (!Serial1) {
    SerialBT->println("ST3215 serial Not ready");
    delay(100);
  }
  SerialBT->println("ST3215 serial Ready!");
}

FingersController::~FingersController() {
}

void FingersController::tendonInstallation() {
  // Working torque at the preset caps first: before CALIBRATE work_torque is 0, and the
  // holding phase (restore before each move) would write a torque limit of 0, so the
  // fingers after the first one would not move.
  u8 allIDs[SERVOS_SIZE] = { INDEX_ID, MIDDLE_ID, RING_ID, THUMB_ID, THUMB_R_ID };
  setMaxTorque(SERVOS_SIZE, allIDs, (u16[]){ (u16)limits.MAX_LOAD, (u16)limits.MAX_LOAD, (u16)limits.MAX_LOAD, (u16)limits.TF_MAX_LOAD, 200 });
  for (int IDX = VectorIdx::Index; IDX <= VectorIdx::ThumbRot; IDX++) {
    int ID = getMotorIdByVectorIndex((VectorIdx)IDX);
    switch (hand_side) {
      case HandSide::LeftSide:
        moveUntilLoadLimitHit(ID, LS_MOTORS_POS_TENDON_INSTALLATION[IDX], 2000, 50);
        break;
      case HandSide::RightSide:
        moveUntilLoadLimitHit(ID, RS_MOTORS_POS_TENDON_INSTALLATION[IDX], 2000, 50);
        break;
    }
  }

  // Keep the working torque while the tendons are installed (no holding phase):
  // the fingers must not yield when the tendons are tensioned.
  restoreWorkTorque(SERVOS_SIZE, allIDs);
}

void FingersController::setCenterOfRange(int motor_id) {
  int result = st.CalibrationOfs(motor_id);
  if (result == 0) {
    SerialBT->println("Successfully calibrated center of range! ");
  } else {
    SerialBT->printf("Failed center of range calibration! Error: %d\n", result);
  }
}

void FingersController::setPinchOffset(int offset) {
  if (abs(offset) > 40) {
    SerialBT->println("Please set a value between -40 and 40\n");
    return;
  }
  for (int i = 0; i < PINCH1_FRAMES; i++) {
    PINCH1_MATRIX[i][VectorIdx::Thumb] = PINCH_GRASP_THUMB_FLEXION + offset;
  }
  for (int i = 0; i < PINCH2_FRAMES; i++) {
    PINCH2_MATRIX[i][VectorIdx::Thumb] = PINCH_GRASP_THUMB_FLEXION + offset;
  }
  SerialBT->printf("Pinch grasp offset: %d\n", offset);
}

void FingersController::calibrateHand() {

  u8 IDN = 5;
  u8 IDN_Flex = 4;
  VectorIdx IDXs[IDN] = { VectorIdx::Index, VectorIdx::Middle, VectorIdx::Ring, VectorIdx::Thumb, VectorIdx::ThumbRot };
  u8 IDs[IDN] = { INDEX_ID, MIDDLE_ID, RING_ID, THUMB_ID, THUMB_R_ID };

  // LeftSide
  s16 LS_START_POS_FOR_OPENING[IDN] = { 1000, 1000, 1000, 1200, 2048 };
  s16 LS_START_POS_FOR_CLOSING[IDN] = { 2500, 2500, 2500, 1200, 2048 };
  s16 LS_END_POS_FOR_OPENING[IDN] = { 50, 50, 50, 50, 50 };
  s16 LS_END_POS_FOR_CLOSING[IDN] = { 4045, 4045, 4045, 4045, 4045 };
  s16 LS_THUMB_FLEXION_START_POS = 50;
  s16 LS_THUMB_ROTATION_START_POS = 50;
  s16 LS_THUMB_ROTATION_END_POS = 4045;
  s16 LS_FLEXION_INCREMENT = 270;
  s16 LS_THUMB_ROT_INCREMENT = 100;

  // RightSide
  s16 RS_START_POS_FOR_OPENING[IDN] = { 3000, 3000, 3000, 2800, 2048 };
  s16 RS_START_POS_FOR_CLOSING[IDN] = { 1500, 1500, 1500, 2800, 2048 };
  s16 RS_END_POS_FOR_OPENING[IDN] = { 4045, 4045, 4045, 4045, 4045 };
  s16 RS_END_POS_FOR_CLOSING[IDN] = { 50, 50, 50, 50, 50 };
  s16 RS_THUMB_FLEXION_START_POS = 4045;
  s16 RS_THUMB_ROTATION_START_POS = 4045;
  s16 RS_THUMB_ROTATION_END_POS = 50;
  s16 RS_FLEXION_INCREMENT = -270;
  s16 RS_THUMB_ROT_INCREMENT = -100;

  // Assign values by Hand Side
  s16 START_POS_FOR_OPENING[IDN];
  s16 START_POS_FOR_CLOSING[IDN];
  s16 END_POS_FOR_OPENING[IDN];
  s16 END_POS_FOR_CLOSING[IDN];
  int THUMB_FLEXION_START_POS;
  int THUMB_ROTATION_START_POS;
  int THUMB_ROTATION_END_POS;
  int FLEXION_INCREMENT;
  int THUMB_ROT_INCREMENT;
  switch (hand_side) {
    case HandSide::LeftSide:
      {
        for (int idx = 0; idx < IDN; idx++) {
          START_POS_FOR_OPENING[idx] = LS_START_POS_FOR_OPENING[idx];
          START_POS_FOR_CLOSING[idx] = LS_START_POS_FOR_CLOSING[idx];
          END_POS_FOR_OPENING[idx] = LS_END_POS_FOR_OPENING[idx];
          END_POS_FOR_CLOSING[idx] = LS_END_POS_FOR_CLOSING[idx];
        }
        THUMB_FLEXION_START_POS = LS_THUMB_FLEXION_START_POS;
        THUMB_ROTATION_START_POS = LS_THUMB_ROTATION_START_POS;
        THUMB_ROTATION_END_POS = LS_THUMB_ROTATION_END_POS;
        FLEXION_INCREMENT = LS_FLEXION_INCREMENT;
        THUMB_ROT_INCREMENT = LS_THUMB_ROT_INCREMENT;
        break;
      }
    case HandSide::RightSide:
      {
        for (int idx = 0; idx < IDN; idx++) {
          START_POS_FOR_OPENING[idx] = RS_START_POS_FOR_OPENING[idx];
          START_POS_FOR_CLOSING[idx] = RS_START_POS_FOR_CLOSING[idx];
          END_POS_FOR_OPENING[idx] = RS_END_POS_FOR_OPENING[idx];
          END_POS_FOR_CLOSING[idx] = RS_END_POS_FOR_CLOSING[idx];
        }
        THUMB_FLEXION_START_POS = RS_THUMB_FLEXION_START_POS;
        THUMB_ROTATION_START_POS = RS_THUMB_ROTATION_START_POS;
        THUMB_ROTATION_END_POS = RS_THUMB_ROTATION_END_POS;
        FLEXION_INCREMENT = RS_FLEXION_INCREMENT;
        THUMB_ROT_INCREMENT = RS_THUMB_ROT_INCREMENT;
        break;
      }
  }

  u16 Speed[IDN] = { 3000, 3000, 3000, 3000, 3000 };
  u8 Acc[IDN] = { 250, 250, 250, 250, 250 };

  //waitKeyPress("Pre-position fingers for opening");
  // Pre-position fingers for opening
  setMaxTorque(IDN, IDs, (u16[]){ 250, 250, 250, 250, 250 });
  moveUntilLoadLimitHit(IDN, IDs, START_POS_FOR_OPENING, Speed, Acc);

  //waitKeyPress("Open flexion calibration");
  // Open flexion calibration
  setMaxTorque(IDN, IDs, (u16[]){ 75, 100, 75, 150, 200 });
  moveUntilLoadLimitHit(IDN, IDs, END_POS_FOR_OPENING, Speed, Acc);

  //waitKeyPress("Move Index , Middle and Ring+Little flexion slightly back..");
  // Move Index , Middle and Ring+Little flexion slightly back..
  moveUntilLoadLimitHit(INDEX_ID, readPos(INDEX_ID) + FLEXION_INCREMENT, 4000, 250);
  moveUntilLoadLimitHit(MIDDLE_ID, readPos(MIDDLE_ID) + FLEXION_INCREMENT, 4000, 250);
  moveUntilLoadLimitHit(RING_ID, readPos(RING_ID) + FLEXION_INCREMENT, 4000, 250);

  //waitKeyPress("Move Thumb Rotation slightly back");
  // Move Thumb Rotation slightly back
  moveUntilLoadLimitHit(THUMB_R_ID, readPos(THUMB_R_ID) + THUMB_ROT_INCREMENT, 4000, 250);
  // Store the min range positions (open flexion)
  setRangeByCurrentPos(IDN, IDXs, RANGE_MIN);

  //waitKeyPress("Pre-position fingers for closing");
  // Pre-position fingers for closing
  setMaxTorque(IDN_Flex, IDs, (u16[]){ 200, 200, 200, 200 });
  moveUntilLoadLimitHit(IDN_Flex, IDs, START_POS_FOR_CLOSING, Speed, Acc);

  //waitKeyPress("Closed flexion calibration");
  // Closed flexion calibration
  setMaxTorque(IDN_Flex, IDs, (u16[]){ 300, 300, 300, 500 });
  moveUntilLoadLimitHit(IDN_Flex, IDs, END_POS_FOR_CLOSING, Speed, Acc);
  setRangeByCurrentPos(IDN_Flex, IDXs, RANGE_MAX);

  // Thumb Rotation Calibration..
  //waitKeyPress("Firstly open the thumb flexion");
  // Firstly open the thumb flexion
  setMaxTorque(THUMB_ID, 500);
  moveUntilLoadLimitHit(VectorIdx::Thumb, 0, 4000, 250);

  //waitKeyPress("Calibrate Closed rotation");
  // Calibrate Closed rotation
  setMaxTorque(THUMB_R_ID, 400);
  moveUntilLoadLimitHit(THUMB_R_ID, THUMB_ROTATION_END_POS, 4000, 250);
  moveUntilLoadLimitHit(THUMB_R_ID, readPos(THUMB_R_ID) - THUMB_ROT_INCREMENT, 4000, 250);  // move slightly back
  setRangeByCurrentPos(VectorIdx::ThumbRot, RANGE_MAX);

  //waitKeyPress("Calibrate Open rotation");
  // Calibrate Open rotation
  moveUntilLoadLimitHit(THUMB_R_ID, THUMB_ROTATION_START_POS, 4000, 250);
  moveUntilLoadLimitHit(THUMB_R_ID, readPos(THUMB_R_ID) + THUMB_ROT_INCREMENT, 4000, 250);  // move slightly back
  setRangeByCurrentPos(VectorIdx::ThumbRot, RANGE_MIN);

  //waitKeyPress("Hand is Calibrated.");
  // Hand is Calibrated.

  //waitKeyPress("Open all");
  // Open all
  setMaxTorque(IDN, IDs, (u16[]){ 200, 200, 200, 200, 200 });
  moveUntilLoadLimitHit(IDN, IDXs, (u8[]){ 0, 0, 0, 0, 0 }, Speed, Acc);

  auto degreeRange = [](int min, int max) {
    return (int)(((double)abs(max - min) / 4096.0) * 360.0);
  };

  // Set final torque: grip (attack) at the preset caps, MAX_LOAD for the fingers and
  // TF_MAX_LOAD for the thumb flexion; the holding phase then drops every servo to HOLD_LOAD.
  setMaxTorque(IDN, IDs, (u16[]){ (u16)limits.MAX_LOAD, (u16)limits.MAX_LOAD, (u16)limits.MAX_LOAD, (u16)limits.TF_MAX_LOAD, 200 });

  // Show information
  SerialBT->println("All servos calibrated!");
  auto iMin = getPosFromFactor(VectorIdx::Index, 0);
  auto iMax = getPosFromFactor(VectorIdx::Index, 100);
  auto iDeg = degreeRange(iMin, iMax);
  auto mMin = getPosFromFactor(VectorIdx::Middle, 0);
  auto mMax = getPosFromFactor(VectorIdx::Middle, 100);
  auto mDeg = degreeRange(mMin, mMax);
  auto rMin = getPosFromFactor(VectorIdx::Ring, 0);
  auto rMax = getPosFromFactor(VectorIdx::Ring, 100);
  auto rDeg = degreeRange(rMin, rMax);
  auto tMin = getPosFromFactor(VectorIdx::Thumb, 0);
  auto tMax = getPosFromFactor(VectorIdx::Thumb, 100);
  auto tDeg = degreeRange(tMin, tMax);
  auto trMin = getPosFromFactor(VectorIdx::ThumbRot, 0);
  auto trMax = getPosFromFactor(VectorIdx::ThumbRot, 100);
  auto trDeg = degreeRange(trMin, trMax);

  SerialBT->printf("I(%d,%d)[%d deg]\n", iMin, iMax, iDeg);
  SerialBT->printf("M(%d,%d)[%d deg]\n", mMin, mMax, mDeg);
  SerialBT->printf("R(%d,%d)[%d deg]\n", rMin, rMax, rDeg);
  SerialBT->printf("T(%d,%d)[%d deg]\n", tMin, tMax, tDeg);
  SerialBT->printf("TR (%d,%d)[%d deg]\n", trMin, trMax, trDeg);
}

int FingersController::getPosFromFactor(int finger_idx, int factor) {
  int absolute_pos_value = map(factor, 0, 100, MOTORS_POS_RANGE[finger_idx][RANGE_MIN], MOTORS_POS_RANGE[finger_idx][RANGE_MAX]);
  absolute_pos_value = limit(absolute_pos_value, MOTORS_POS_RANGE[finger_idx][RANGE_MIN], MOTORS_POS_RANGE[finger_idx][RANGE_MAX]);
  return absolute_pos_value;
}

int FingersController::getFactorFromPos(int finger_idx, s16 pos) {
  if (MOTORS_POS_RANGE[finger_idx][RANGE_MIN] == MOTORS_POS_RANGE[finger_idx][RANGE_MAX]) return 0;  // not calibrated
  int factor = map(pos, MOTORS_POS_RANGE[finger_idx][RANGE_MIN], MOTORS_POS_RANGE[finger_idx][RANGE_MAX], 0, 100);
  return limit(factor, 0, 100);
}

int FingersController::getTrajectorySize(GraspType grasp_type) {

  switch (grasp_type) {
    case POWER:
      return POWER_FRAMES;
    case BAR:
      return BAR_FRAMES;
    case MONKEY:
      return MONKEY_FRAMES;
    case PINCH1:
      return PINCH1_FRAMES;
    case PINCH2:
      return PINCH2_FRAMES;
  }
  return -1;  //grasp_type not found
}

void FingersController::getDataFromTrajectory(GraspType graspType, int frame, int data[6]) {

  // Get the correct matrix based on grasp_type
  const int(*matrix)[ANY_MATRIX_COLS] = nullptr;  // Pointer to 2D array with 6 columns
  int frameCount = 0;

  switch (graspType) {
    case POWER:
      matrix = POWER_MATRIX;
      frameCount = POWER_FRAMES;
      break;
    case BAR:
      matrix = BAR_MATRIX;
      frameCount = BAR_FRAMES;
      break;
    case MONKEY:
      matrix = MONKEY_MATRIX;
      frameCount = MONKEY_FRAMES;
      break;
    case PINCH1:
      matrix = PINCH1_MATRIX;
      frameCount = PINCH1_FRAMES;
      break;
    case PINCH2:
      matrix = PINCH2_MATRIX;
      frameCount = PINCH2_FRAMES;
      break;
    default:
      // Error: unknown grasp type
      for (int i = 0; i < ANY_MATRIX_COLS; i++) data[i] = -1;
      return;
  }

  // Check frame bounds
  if (frame < 0 || frame >= frameCount) {
    // Error: frame out of range
    for (int i = 0; i < ANY_MATRIX_COLS; i++) data[i] = -1;
    return;
  }

  // Copy the data (all 6 finger values for this frame)
  for (int col = 0; col < ANY_MATRIX_COLS; col++) {
    data[col] = matrix[frame][col];
  }
}

void FingersController::prepareGrasp(GraspType graspType) {

  SerialBT->println("Preparing Grasp");
  u8 IDN = 5;
  u8 IDs[IDN] = { INDEX_ID, MIDDLE_ID, RING_ID, THUMB_ID, THUMB_R_ID };
  s16 Pos[IDN];
  u16 Speed[IDN] = { 2000, 2000, 2000, 2000, 2000 };
  u8 Acc[IDN] = { 200, 200, 200, 200, 200 };

  int data[ANY_MATRIX_COLS];
  getDataFromTrajectory(graspType, 0, data);
  for (int idx = 0; idx <= VectorIdx::ThumbRot; idx++) {
    Pos[idx] = getPosFromFactor(idx, data[idx]);
  }

  moveUntilLoadLimitHit(IDN, IDs, Pos, Speed, Acc);
  delay(10);

  SerialBT->println("Grasp Prepared");
}

void FingersController::grasp(const GraspType graspType, const int graspFactor) {

  u8 IDN = 5;
  u8 IDs[IDN] = { INDEX_ID, MIDDLE_ID, RING_ID, THUMB_ID, THUMB_R_ID };
  s16 Pos[IDN];
  u16 Speed[IDN] = { 2000, 2000, 2000, 2000, 2000 };
  u8 Acc[IDN] = { 0, 0, 0, 0, 0 };  // 0 = maximum acceleration (SWEEP 28/11: shortest reversal delay)

  bool positionSet = false;
  for (size_t frame = 0; frame < getTrajectorySize(graspType) - 1; frame++) {
    int currFrame[ANY_MATRIX_COLS];
    int nextFrame[ANY_MATRIX_COLS];
    getDataFromTrajectory(graspType, frame, currFrame);
    getDataFromTrajectory(graspType, frame + 1, nextFrame);
    int currGraspFactor = currFrame[VectorIdx::Factor];
    int nextGraspFactor = nextFrame[VectorIdx::Factor];
    if (graspFactor >= currGraspFactor && graspFactor <= nextGraspFactor) {
      for (int col = VectorIdx::Index; col <= VectorIdx::ThumbRot; col++) {  // iterate fingers
        int currPos = getPosFromFactor(col, currFrame[col]);
        int nextPos = getPosFromFactor(col, nextFrame[col]);
        Pos[col] = map(graspFactor, currGraspFactor, nextGraspFactor, currPos, nextPos);
        Pos[col] = limit(Pos[col], currPos, nextPos);
      }
      positionSet = true;
      break;
    }
  }

  if (positionSet) {
    // moveUntilLoadLimitHit(IDN, IDs, Pos, Speed, Acc);
    move(IDN, IDs, Pos, Speed, Acc);
  }
}

int FingersController::getMotorIdByVectorIndex(const VectorIdx idx) {
  return idx + 1;
}

int FingersController::getVectorIndexByMotorID(const int motor_id) {
  if (motor_id > 0) {
    return motor_id - 1;
  } else
    return -1;  // not valid
}


// void FingersController::moveFingerAsync(const int factor, VectorIdx idx, u16 speed, u8 acc) {
//   s16 pos = map(factor, 0, 100, MOTORS_POS_RANGE[idx][RANGE_MIN], MOTORS_POS_RANGE[idx][RANGE_MAX]);
//   pos = limit(pos, MOTORS_POS_RANGE[idx][RANGE_MIN], MOTORS_POS_RANGE[idx][RANGE_MAX]);
//   moveFingerAsync(pos, getMotorIdByVectorIndex(idx), speed, acc);
// }

// void FingersController::moveFingerAsync(const s16 pos, const u8 ID, const u16 speed, const u8 acc) {
//   u8 IDN = 1;
//   u8 IDs[IDN] = { ID };
//   u16 Speed[IDN] = { speed };
//   u8 Acc[IDN] = { acc };
//   s16 Pos[IDN] = { pos };
//   st.SyncWritePosEx(IDs, IDN, Pos, Speed, Acc);
// }

int FingersController::readPos(const u8 ID) {
  return st.ReadPos(ID);
}

void FingersController::readFactors(u8 factors[5]) {

  u8 IDs[SERVOS_SIZE] = { INDEX_ID, MIDDLE_ID, RING_ID, THUMB_ID, THUMB_R_ID };
  s16 positions[SERVOS_SIZE];
  readPositions(SERVOS_SIZE, IDs, positions);

  for (int idx = 0; idx < SERVOS_SIZE; idx++) {
    factors[idx] = getFactorFromPos(idx, positions[idx]);
  }
}

bool FingersController::isMoving(const u8 ID) {
  bool moving = st.ReadMove(ID) == 1 ? true : false;
  return moving;
}

void FingersController::printLoad() {
  SerialBT->print("LOAD : TR: ");
  SerialBT->print(st.ReadLoad(THUMB_R_ID));
  SerialBT->print("  TF: ");
  SerialBT->print(st.ReadLoad(THUMB_ID));
  SerialBT->print("  IF: ");
  SerialBT->print(st.ReadLoad(INDEX_ID));
  SerialBT->print("  MF: ");
  SerialBT->print(st.ReadLoad(MIDDLE_ID));
  SerialBT->print("  RLF: ");
  SerialBT->println(st.ReadLoad(RING_ID));
}

int FingersController::readLoad(const u8 ID) {
  return st.ReadLoad(ID);
}

int FingersController::readCurrent(const u8 ID) {
  return st.ReadCurrent(ID);
}

void FingersController::action(const FingersController::GraspType grasp_type, const int factor) {
  grasp(grasp_type, factor);
}

void FingersController::pingTest(const u8 ID) {
  int res = st.Ping(ID);
  if (res != -1) {
    Serial.print("Servo ID:");
    Serial.println(ID, DEC);
    SerialBT->printf("Servo ID: %d \n", ID);
    delay(100);
  } else {
    Serial.println("Ping servo ID error!");
    SerialBT->printf("Ping servo ID error!\n");
    delay(100);
  }
}

int FingersController::readTemper(const u8 ID) {
  return st.ReadTemper(ID);
}

int FingersController::readMaxTorque(u8 ID) {
  int torqueLimit = st.readWord(ID, SMS_STS_TORQUE_LIMIT_L);
  if (torqueLimit == -1) {
    SerialBT->print("Error reading torque limit for servo ");
    SerialBT->println(ID);
    return -1;  // Error code
  }
  return torqueLimit;  // Returns 0-1000 (1000 = 100% max torque)
}

void FingersController::printFeedback(const int id) {
  int Pos;
  int Speed;
  int Load;
  int Voltage;
  int Temper;
  int Move;
  int Current;
  int MaxTorque;
  if (st.FeedBack(id) != -1) {
    Pos = st.ReadPos(id);
    Speed = st.ReadSpeed(id);
    Load = st.ReadLoad(id);
    Voltage = st.ReadVoltage(id);
    Temper = st.ReadTemper(id);
    Move = st.ReadMove(id);
    Current = st.ReadCurrent(id);
    MaxTorque = readMaxTorque(id);
    SerialBT->printf("ID:%d, P:%d, L:%d, V:%d, T:%d, M:%d, C:%d, MaxT:%d\n", id, Pos, Load, Voltage, Temper, Move, Current, MaxTorque);
    delay(10);
  } else {
    SerialBT->println("FeedBack ERROR!");
    delay(500);
  }
}

void FingersController::changeID(const int currentId, const int newId) {
  st.unLockEprom(currentId);                   // Unlock EPROM-SAFE
  st.writeByte(currentId, SMS_STS_ID, newId);  // Change ID
  st.LockEprom(newId);                         // EPROM-SAFE is locked

  int ID = st.Ping(newId);
  if (ID == newId) {
    SerialBT->println("New ID successfully set!");
  } else {
    SerialBT->println("FAILED to set new ID!");
  }
}

void FingersController::readPositions(u8 IDN, u8 IDs[], s16 positions[]) {

  // Drop stale bytes before a sync read: SCServo 1.0.2 does not (unlike its other read/write
  // functions), so one bad reply desynchronised the following reads too (fixed upstream in FTServo 2.0).
  while (st.pSerial->read() != -1) {}
  st.syncReadPacketTx(IDs, IDN, SMS_STS_PRESENT_POSITION_L, 2);

  for (int i = 0; i < IDN; i++) {
    // When a servo misses the sync read, its last valid position is returned (never the
    // caller's uninitialised array, which ROSPOS turned into 0 or 100, e.g. on a servo power drop).
    int c = (IDs[i] >= 1 && IDs[i] <= SERVOS_SIZE) ? IDs[i] - 1 : 0;
    positions[i] = fbPos[c];
    u8 data[2];
    if (st.syncReadPacketRx(IDs[i], data) == 2) {
      // Use the built-in decoder!
      positions[i] = (s16)st.syncReadRxPacketToWrod(15);  // 15 = negative bit for position
      fbPos[c] = positions[i];
    }
  }
}

void FingersController::readFeedback(s16 load[5], u8 voltage[5],
                                     u8 temperature[5], s16 current[5]) {
  u8 IDs[SERVOS_SIZE] = { INDEX_ID, MIDDLE_ID, RING_ID, THUMB_ID, THUMB_R_ID };

  readFeedback(SERVOS_SIZE, IDs, load, voltage, temperature, current);
}

// Reads load, voltage, temperature, and current for all servos in a single
// sync-read transaction. Each output array must be sized to >= IDN elements.
//
// Units (STS series):
//   load        : 0.1% steps, signed (sign bit 10)
//   voltage[]   : 0.1 V steps  (e.g. 120 = 12.0 V)
//   temperature : °C
//   current[]   : ~6.5 mA steps, signed (sign bit 15)
void FingersController::readFeedback(u8 IDN, u8 IDs[],
                                     s16 load[],
                                     u8 voltage[],
                                     u8 temperature[],
                                     s16 current[]) {

  // Contiguous block: PRESENT_LOAD_L (60) .. PRESENT_CURRENT_H (70) = 11 bytes.
  const u8 startAddr = SMS_STS_PRESENT_LOAD_L;                                 // 60
  const u8 blockLen = SMS_STS_PRESENT_CURRENT_H - SMS_STS_PRESENT_LOAD_L + 1;  // 11

  // Drop stale bytes before a sync read: SCServo 1.0.2 does not (unlike its other read/write
  // functions), so one bad reply desynchronised the following reads too (fixed upstream in FTServo 2.0).
  while (st.pSerial->read() != -1) {}
  st.syncReadPacketTx(IDs, IDN, startAddr, blockLen);

  for (int i = 0; i < IDN; i++) {
    // When a servo misses the sync read, its last valid values are returned (never the
    // caller's uninitialised arrays, which printed garbage such as ROSAMPR -9368 5277).
    int c = (IDs[i] >= 1 && IDs[i] <= SERVOS_SIZE) ? IDs[i] - 1 : 0;
    load[i] = fbLoad[c];
    voltage[i] = fbVolt[c];
    temperature[i] = fbTemp[c];
    current[i] = fbCurrent[c];
    u8 data[blockLen];
    if (st.syncReadPacketRx(IDs[i], data) == blockLen) {

      // Offsets relative to startAddr (60):
      //   [0..1] load    (60,61)
      //   [2]    voltage (62)
      //   [3]    temp    (63)
      //   [9..10] current (69,70)

      // --- Load: little-endian, sign bit at position 10 ---
      u16 rawLoad = (u16)(data[0] | (data[1] << 8));
      load[i] = (rawLoad & (1 << 10)) ? -(s16)(rawLoad & 0x03FF)
                                      : (s16)(rawLoad & 0x03FF);

      // --- Voltage (1 byte) ---
      voltage[i] = data[2];

      // --- Temperature (1 byte) ---
      temperature[i] = data[3];

      // --- Current: little-endian, sign bit at position 15 ---
      u16 rawCurrent = (u16)(data[9] | (data[10] << 8));
      current[i] = (rawCurrent & 0x8000) ? -(s16)(rawCurrent & 0x7FFF)
                                         : (s16)(rawCurrent & 0x7FFF);
      fbLoad[c] = load[i];
      fbVolt[c] = voltage[i];
      fbTemp[c] = temperature[i];
      fbCurrent[c] = current[i];
    }
  }
}

bool FingersController::posMatch(u8 IDN, u8 IDs[], s16 target_pos[]) {

  s16 cur_pos[SERVOS_SIZE];
  readPositions(IDN, IDs, cur_pos);

  bool allClose = true;
  int tolerance = 100;
  for (int i = 0; i < IDN; i++) {
    allClose = allClose && isClose(cur_pos[i], target_pos[i], tolerance);
  }
  return allClose;
}

// // Returns false if timed out
bool FingersController::posMatchWait(u8 IDN, u8 IDs[], s16 target_pos[], const unsigned long timeout) {
  auto t1 = millis();
  while (!posMatch(IDN, IDs, target_pos)) {
    delay(10);
    if (millis() - t1 > timeout) {
      return false;
    }
  }
  return true;
}

bool FingersController::posMatch(u8 IDN, u8 pos1[], u8 pos2[], u8 thr) {
  for (int i = 0; i < IDN; i++) {
    if (abs(pos1[i] - pos2[i]) > thr) {
      return false;
    }
  }
  return true;
}

bool FingersController::stalled(u8 IDN, u8 IDs[]) {
  for (u8 id = 0; id < IDN; id++) {
    if (st.ReadMove(IDs[id])) {
      return false;
    }
  }
  return true;
}

void FingersController::setCurPosAsTarget(u8 IDN, u8 IDs[]) {
  s16 curPos[SERVOS_SIZE];
  u16 Speed[SERVOS_SIZE];
  u8 Acc[SERVOS_SIZE];
  readPositions(IDN, IDs, curPos);
  for (int i = 0; i < IDN; i++) {
    Speed[i] = 2000;
    Acc[i] = 200;
  }
  writeGoals(IDN, IDs, curPos, Speed, Acc);
}

void FingersController::moveUntilLoadLimitHit(u8 IDN, VectorIdx IDXs[], const u8 Factor[], u16 Speed[], u8 Acc[]) {

  u8 IDs[IDN];
  s16 Pos[IDN];
  for (u8 i = 0; i < IDN; i++) {
    IDs[i] = getMotorIdByVectorIndex(IDXs[i]);
    Pos[i] = getPosFromFactor(IDXs[i], Factor[i]);
  }
  moveUntilLoadLimitHit(IDN, IDs, Pos, Speed, Acc);
}

void FingersController::moveUntilLoadLimitHit(VectorIdx idx, const int factor, u16 speed, u8 acc) {
  s16 pos = map(factor, 0, 100, MOTORS_POS_RANGE[idx][RANGE_MIN], MOTORS_POS_RANGE[idx][RANGE_MAX]);
  pos = limit(pos, MOTORS_POS_RANGE[idx][RANGE_MIN], MOTORS_POS_RANGE[idx][RANGE_MAX]);
  moveUntilLoadLimitHit(getMotorIdByVectorIndex(idx), pos, speed, acc);
}

void FingersController::move(u8 IDN, VectorIdx IDXs[], const u8 Factor[], u16 Speed[], u8 Acc[]) {

  u8 IDs[IDN];
  s16 Pos[IDN];
  for (u8 i = 0; i < IDN; i++) {
    IDs[i] = getMotorIdByVectorIndex(IDXs[i]);
    Pos[i] = getPosFromFactor(IDXs[i], Factor[i]);
  }

  move(IDN, IDs, Pos, Speed, Acc);
}

void FingersController::move(u8 IDN, u8 IDs[], s16 Pos[], u16 Speed[], u8 Acc[]) {
  // Only the servos with a new goal: a repeated command (e.g. ROS streamed at a fixed rate)
  // must not restore the working torque of a servo that is holding an object.
  u8 ids[SERVOS_SIZE];
  s16 pos[SERVOS_SIZE];
  u16 spd[SERVOS_SIZE];
  u8 acc[SERVOS_SIZE];
  u8 n = 0;
  for (u8 i = 0; i < IDN && n < SERVOS_SIZE; i++) {
    if (IDs[i] < 1 || IDs[i] > SERVOS_SIZE) continue;
    if (cmdGoal[IDs[i] - 1] == Pos[i]) continue;
    ids[n] = IDs[i];
    pos[n] = Pos[i];
    spd[n] = Speed[i];
    acc[n] = Acc[i];
    n++;
  }
  if (hold_log) {
    SerialBT->printf("HOLDLOG %lu move", millis());
    for (u8 i = 0; i < n; i++) SerialBT->printf(" id %d goal %d", ids[i], pos[i]);
    SerialBT->println();
  }
  if (n == 0) return;
  noteMoveStart(n, ids, pos);
  restoreWorkTorque(n, ids);
  // Carrot: the servo gets a goal at most carrot_lead steps ahead of the finger, moved forward
  // by holdUpdate() every 20 ms up to the final goal. On an object the servo's internal
  // setpoint can run at most carrot_lead beyond the finger, so an opposite command is followed
  // at once (test 28/11: with the far goal the setpoint ran on and an opening came up to 0.8 s late).
  s16 first[SERVOS_SIZE];
  for (u8 i = 0; i < n; i++) {
    int k = ids[i] - 1;
    int d = pos[i] - moveStartPos[k];
    carrying[k] = carrot_lead > 0 && abs(d) > carrot_lead + 50;
    first[i] = carrying[k] ? moveStartPos[k] + (d > 0 ? carrot_lead : -carrot_lead) : pos[i];
    carrotGoal[k] = first[i];
    carrySpeed[k] = spd[i];
    carryAcc[k] = acc[i];
  }
  writeGoals(n, ids, first, spd, acc);
  unsigned long t = millis();
  for (u8 i = 0; i < n; i++) {
    int k = ids[i] - 1;
    cmdGoal[k] = pos[i];
    resyncPending[k] = false;
    following[k] = false;
    holdPending[k] = true;  // hold once this servo stops (see holdUpdate)
    holdCheckAt[k] = t + 100;
    holdStable[k] = 0;
    holdLastPos[k] = -1;
  }
}

void FingersController::moveUntilLoadLimitHit(u8 IDN, u8 IDs[], s16 Pos[], u16 Speed[], u8 Acc[]) {

  noteMoveStart(IDN, IDs, Pos);
  restoreWorkTorque(IDN, IDs);
  writeGoals(IDN, IDs, Pos, Speed, Acc);
  for (u8 i = 0; i < IDN; i++)
    if (IDs[i] >= 1 && IDs[i] <= SERVOS_SIZE) {
      cmdGoal[IDs[i] - 1] = Pos[i];
      resyncPending[IDs[i] - 1] = false;
      following[IDs[i] - 1] = false;
    }
  delay(100);
  unsigned long t1 = millis();
  const unsigned long TIMEOUT_MS = 6000;  // 6 second timeout
  while (!stalled(IDN, IDs)) {
    delay(10);
    yield();
    if (millis() - t1 > TIMEOUT_MS) {
      SerialBT->println("ERROR: moveUntilLoadLimitHit timeout!");
      break;
    }
  }
  if (hold_log)
    for (u8 i = 0; i < IDN; i++) SerialBT->printf("HOLDLOG %lu hold id %d (blocking move end)\n", millis(), IDs[i]);
  setCurPosAsTarget(IDN, IDs);
  // The goal is now where the servo stopped: the next move() must always be executed.
  for (u8 i = 0; i < IDN; i++)
    if (IDs[i] >= 1 && IDs[i] <= SERVOS_SIZE) cmdGoal[IDs[i] - 1] = -1;
  applyHoldTorque(IDN, IDs);
}

void FingersController::moveUntilLoadLimitHit(u8 ID, s16 pos, u16 speed, u8 acc) {
  u8 IDN = 1;
  u8 IDs[IDN] = { ID };
  s16 Pos[IDN] = { pos };
  u16 Speed[IDN] = { speed };
  u8 Acc[IDN] = { acc };
  moveUntilLoadLimitHit(IDN, IDs, Pos, Speed, Acc);
}

const FingersController::PowerPreset *FingersController::findPowerPreset(const String &name) {
  for (int i = 0; i < POWER_PRESETS_COUNT; i++) {
    if (name == POWER_PRESETS[i].name) return &POWER_PRESETS[i];
  }
  return nullptr;
}

bool FingersController::setPowerPreset(const String &name) {
  const PowerPreset *p = findPowerPreset(name);
  if (!p) return false;
  limits = p->limits;
  power_preset_name = p->name;
  return true;
}

// Torque limit of one servo, capped by the active power preset.
u16 FingersController::respectTorqueLimits(u8 ID, u16 torque) const {
  int cap = (ID == THUMB_ID) ? limits.TF_MAX_LOAD : limits.MAX_LOAD;
  return (u16)min(cap, (int)torque);
}

void FingersController::setMaxTorque(const u8 ID, const u16 maxTorque) {

  auto limitedMaxTorque = respectTorqueLimits(ID, maxTorque);
  if (ID >= 1 && ID <= SERVOS_SIZE) {
    work_torque[ID] = limitedMaxTorque;
    holdActive[ID - 1] = false;  // the limit is now the working torque
  }
  // Torque NOT switched off and on around the write: the torque limit (register 48) is in RAM
  // and can be written with the torque on. If enabled, the servo moves its goal to the current
  // position and does not push any more (the new limit would have no effect on a held object).
  // st.EnableTorque(ID, 0);  // Disable torque
  st.writeWord(ID, SMS_STS_TORQUE_LIMIT_L, limitedMaxTorque);
  // st.EnableTorque(ID, 1);  // Enable with limit
}

void FingersController::setMaxTorque(const u8 IDN, u8 IDs[], const u16 MaxTorque[]) {
  // Prepare 2-byte torque values
  u8 bytes[2 * IDN];  // 5 servos × 2 bytes each

  // Convert to bytes
  for (int i = 0; i < IDN; i++) {
    auto maxTorque = respectTorqueLimits(IDs[i], MaxTorque[i]);
    if (IDs[i] >= 1 && IDs[i] <= SERVOS_SIZE) {
      work_torque[IDs[i]] = maxTorque;
      holdActive[IDs[i] - 1] = false;  // the limit is now the working torque
    }
    bytes[i * 2] = maxTorque & 0xFF;             // Low byte
    bytes[i * 2 + 1] = (maxTorque >> 8) & 0xFF;  // High byte
  }
  // ONE SYNC WRITE - minimal delay!
  st.syncWrite(IDs, IDN, SMS_STS_TORQUE_LIMIT_L, bytes, 2);
  for (int i = 0; i < IDN; i++) verifyWord(IDs[i], SMS_STS_TORQUE_LIMIT_L, (u16)(bytes[i * 2] | (bytes[i * 2 + 1] << 8)));
}

void FingersController::setRangeByCurrentPos(u8 IDN, VectorIdx IDXs[], u8 rangeIndex) {
  for (u8 i = 0; i < IDN; i++) {
    setRangeByCurrentPos(IDXs[i], rangeIndex);
  }
}

void FingersController::setRangeByCurrentPos(VectorIdx IDX, u8 rangeIndex) {
  MOTORS_POS_RANGE[IDX][rangeIndex] = readPos(getMotorIdByVectorIndex(IDX));
  SerialBT->printf("Set IDX %d POS: %d\n", IDX, MOTORS_POS_RANGE[IDX][rangeIndex]);
}

// Safety
// Servo names by id (1..5), for messages.
static const char *servoName(int id) {
  static const char *NAMES[] = { "?", "index flexion", "middle flexion", "ring+little flexion", "thumb flexion", "thumb rotation" };
  return (id >= 1 && id <= 5) ? NAMES[id] : NAMES[0];
}

int FingersController::hotServo(int *temp) const {
  int hot = 0, hotT = -1;
  for (int i = 0; i < SERVOS_SIZE; i++) {
    if (hotWarned[i] && lastValidTemp[i] > hotT) {
      hot = i + 1;
      hotT = lastValidTemp[i];
    }
  }
  if (temp) *temp = hotT;
  return hot;
}

void FingersController::safetyFeature() {
  for (int id = 1; id <= FingersController::SERVOS_SIZE; id++) {
    const int i = id - 1;
    auto c = readCurrent(id);
    auto l = readLoad(id);
    auto t = readTemper(id);

    // Filter corrupted temperature values: out-of-range readings are dropped, the others go
    // into a 5-sample window (one per second) and every decision uses the MEDIAN of the
    // window, so one or two wrong readings in a row cannot trigger WARN HOT or OVER_TEMP
    // (observed 08/11/2026: a single 58 C reading between 50-51 C stopped an endurance test).
    // A real rise is followed with about 2-3 s of delay.
    bool tempValueInsideRange = (t >= 0 && t <= 120);
    bool tempValueIsValid = false;
    if (tempValueInsideRange) {
      tempWin[i][tempWinPos[i]] = t;
      tempWinPos[i] = (tempWinPos[i] + 1) % TEMP_WIN;
      if (tempWinCount[i] < TEMP_WIN) tempWinCount[i]++;
      int n = tempWinCount[i];
      int sorted[TEMP_WIN];
      for (int k = 0; k < n; k++) sorted[k] = tempWin[i][k];
      for (int a = 1; a < n; a++) {  // insertion sort, n <= 5
        int v = sorted[a], b = a - 1;
        while (b >= 0 && sorted[b] > v) { sorted[b + 1] = sorted[b]; b--; }
        sorted[b + 1] = v;
      }
      t = sorted[n / 2];  // median
      tempValueIsValid = true;
      lastValidTemp[i] = t;
    }

    // Early temperature warning (before the OVER_TEMP torque cut)
    if (tempValueInsideRange && tempValueIsValid) {
      if (!hotWarned[i] && t >= warnTemp()) {
        SerialBT->printf("WARN HOT: servo %d (%s) %d C, torque cut at %d C: put the object down, new closing commands refused\n",
                         id, servoName(id), t, limits.OVER_TEMP);
        hotWarned[i] = true;
      } else if (hotWarned[i] && t <= warnTemp() - 3) {
        SerialBT->printf("INFO COOL: servo %d (%s) %d C, closing commands allowed again\n", id, servoName(id), t);
        hotWarned[i] = false;
      }
    }

    bool overCurrent = c >= limits.OVER_CURRENT;
    bool overLoad = l >= limits.OVER_LOAD;
    bool overTemp = tempValueInsideRange && tempValueIsValid && t >= limits.OVER_TEMP;
    bool fault = overCurrent || overLoad || overTemp;

    if (fault) {
      enableTorque(id, false);
      if (!safetyTripped[i]) {  // report once, when the fault starts
        SerialBT->printf("SAFETY: servo %d (%s) torque OFF, preset %s:", id, servoName(id), power_preset_name);
        if (overCurrent) SerialBT->printf(" CURRENT %d mA >= limit %d mA (OVER_CURRENT %d);", (int)(c * 6.5), (int)(limits.OVER_CURRENT * 6.5), limits.OVER_CURRENT);
        if (overLoad) SerialBT->printf(" LOAD %d >= limit %d (OVER_LOAD, torque cap MAX_LOAD %d / TF_MAX_LOAD %d);", l, limits.OVER_LOAD, limits.MAX_LOAD, limits.TF_MAX_LOAD);
        if (overTemp) SerialBT->printf(" TEMPERATURE %d C >= limit %d C (OVER_TEMP);", t, limits.OVER_TEMP);
        SerialBT->println();
        safetyTripped[i] = true;
      }
    } else {
      enableTorque(id, true);
      if (safetyTripped[i]) {
        SerialBT->printf("SAFETY: servo %d (%s) torque ON again (current %d mA, load %d, temperature %d C)\n", id, servoName(id), (int)(c * 6.5), l, t);
        safetyTripped[i] = false;
      }
    }
  }
}

// ---------- Holding phase ----------

void FingersController::writeTorqueLimits(u8 IDN, u8 IDs[], const u16 torque[]) {
  u8 bytes[2 * IDN];
  for (int i = 0; i < IDN; i++) {
    bytes[i * 2] = torque[i] & 0xFF;
    bytes[i * 2 + 1] = (torque[i] >> 8) & 0xFF;
  }
  st.syncWrite(IDs, IDN, SMS_STS_TORQUE_LIMIT_L, bytes, 2);
  for (int i = 0; i < IDN; i++) verifyWord(IDs[i], SMS_STS_TORQUE_LIMIT_L, torque[i]);
}

// Before a move: remembers where each servo starts, the direction and the time (hold check).
void FingersController::noteMoveStart(u8 IDN, u8 IDs[], s16 Pos[]) {
  s16 cur[SERVOS_SIZE];
  readPositions(IDN, IDs, cur);
  for (u8 i = 0; i < IDN && i < SERVOS_SIZE; i++) {
    if (IDs[i] < 1 || IDs[i] > SERVOS_SIZE) continue;
    int k = IDs[i] - 1;
    int d = Pos[i] - cur[i];
    int dir = abs(d) <= 8 ? 0 : (d > 0 ? 1 : -1);
    pushDir[k] = dir;
    moveStartPos[k] = cur[i];
    moveStartMs[k] = millis();
  }
}

// A sync write has no reply, so a lost packet goes unnoticed (test 28/11: the middle finger
// missed the opening goal and kept closing). Read the register back and, if it differs,
// write it again to that servo alone, at most 3 times.
void FingersController::verifyWord(u8 id, u8 addr, u16 value) {
  for (int tries = 0; tries < 3; tries++) {
    int v = st.readWord(id, addr);
    if (v == (int)value) return;
    st.writeWord(id, addr, value);
    if (hold_log) SerialBT->printf("HOLDLOG %lu rewrite id %d reg %d read %d want %d\n", millis(), id, addr, v, value);
  }
}

// Goals by sync write, then each one checked and written again if it was lost.
void FingersController::writeGoals(u8 IDN, u8 IDs[], s16 Pos[], u16 Speed[], u8 Acc[]) {
  s16 p[SERVOS_SIZE];
  for (u8 i = 0; i < IDN && i < SERVOS_SIZE; i++) p[i] = Pos[i];  // SyncWritePosEx changes the array
  st.SyncWritePosEx(IDs, IDN, Pos, Speed, Acc);
  for (u8 i = 0; i < IDN && i < SERVOS_SIZE; i++) {
    for (int tries = 0; tries < 3; tries++) {
      int v = st.readWord(IDs[i], SMS_STS_GOAL_POSITION_L);
      if (v == (int)p[i]) break;
      st.WritePosEx(IDs[i], p[i], Speed[i], Acc[i]);
      if (hold_log) SerialBT->printf("HOLDLOG %lu rewrite id %d goal read %d want %d\n", millis(), IDs[i], v, p[i]);
    }
  }
}

// Back to the working torque before a movement: always written for every listed servo
// (test 28/11: a servo left at HOLD_LOAD opened very slowly), not only when it is known
// to be holding.
void FingersController::restoreWorkTorque(u8 IDN, u8 IDs[]) {
  u8 ids[SERVOS_SIZE];
  u16 torque[SERVOS_SIZE];
  u8 n = 0;
  for (u8 i = 0; i < IDN && n < SERVOS_SIZE; i++) {
    if (IDs[i] < 1 || IDs[i] > SERVOS_SIZE || work_torque[IDs[i]] == 0) continue;
    ids[n] = IDs[i];
    torque[n] = work_torque[IDs[i]];
    holdActive[IDs[i] - 1] = false;
    n++;
  }
  if (n > 0) writeTorqueLimits(n, ids, torque);
  if (hold_log)
    for (u8 i = 0; i < n; i++) SerialBT->printf("HOLDLOG %lu restore id %d torque %d\n", millis(), ids[i], torque[i]);
}

// Lower the listed servos to HOLD_LOAD (never above their working torque).
void FingersController::applyHoldTorque(u8 IDN, u8 IDs[]) {
  u8 ids[SERVOS_SIZE];
  u16 torque[SERVOS_SIZE];
  u8 n = 0;
  for (u8 i = 0; i < IDN && n < SERVOS_SIZE; i++) {
    if (IDs[i] < 1 || IDs[i] > SERVOS_SIZE) continue;
    u16 w = work_torque[IDs[i]];
    ids[n] = IDs[i];
    torque[n] = (w > 0 && w < limits.HOLD_LOAD) ? w : (u16)limits.HOLD_LOAD;
    holdActive[IDs[i] - 1] = true;
    holdPending[IDs[i] - 1] = false;
    n++;
  }
  if (n > 0) writeTorqueLimits(n, ids, torque);
}

// Called from the main loop: every 50 ms, each servo moved by move() is checked on its own.
// It has finished when it is within 8 steps of its goal, or its position changed by at most
// 2 steps over 2 checks while it reports "not moving", or over 4 checks (200 ms) in any case
// (pushing on an object). The "moving" flag alone is not enough: test 28/11, index and
// middle got the hold torque at the start of the opening and opened very slowly.
// Then: with stopOnLoadHit its goal becomes the reached position; it drops to HOLD_LOAD.
void FingersController::holdUpdate() {
  if ((long)(millis() - hold_next_check) < 0) return;
  hold_next_check = millis() + 20;
  // Carrot: move each carrying servo's goal forward, carrot_lead steps ahead of the finger.
  for (int k = 0; k < SERVOS_SIZE; k++) {
    if (!carrying[k]) continue;
    u8 id = k + 1;
    int p = st.ReadPos(id);
    if (p < 0) continue;
    int dir = cmdGoal[k] > moveStartPos[k] ? 1 : -1;
    int next = p + dir * carrot_lead;
    if ((cmdGoal[k] - next) * dir <= 0) {  // final goal within reach
      next = cmdGoal[k];
      carrying[k] = false;
    } else if ((next - carrotGoal[k]) * dir < 20) {
      continue;  // not advanced enough (or blocked): keep the current goal
    }
    carrotGoal[k] = next;
    u8 ids[1] = { id };
    s16 p1[1] = { (s16)next };
    u16 v1[1] = { carrySpeed[k] };
    u8 a1[1] = { carryAcc[k] };
    st.SyncWritePosEx(ids, 1, p1, v1, a1);
  }
  // Second resync: the servo sometimes ignores a goal written while its trajectory is still
  // running (test 28/11: the setpoint stayed at the far goal, opening ~0.75 s late). When the
  // old trajectory has finished (moving = 0), write the goal again, 1 step apart so the
  // servo sees a change and plans a new trajectory back to the finger.
  for (int k = 0; k < SERVOS_SIZE; k++) {
    if (!resyncPending[k] || holdPending[k]) continue;
    u8 id = k + 1;
    int moving = st.ReadMove(id);
    if (moving != 0) {
      if (millis() - resyncAt[k] > 5000) resyncPending[k] = false;  // give up
      continue;
    }
    resyncPending[k] = false;
    u8 ids[1] = { id };
    s16 p1[1] = { (s16)(resyncGoal[k] + 1) };
    u16 v1[1] = { 3000 };
    u8 a1[1] = { 0 };
    writeGoals(1, ids, p1, v1, a1);
    if (hold_log) SerialBT->printf("HOLDLOG %lu resync id %d goal %d\n", millis(), id, p1[0]);
  }
  // Follow (STOPONHIT OFF): a finger holding an object short of its goal that moves more than
  // 30 steps towards the goal (the object yields or is removed) gets the carrot again, up to
  // the commanded goal and never beyond, with the working torque (test 29/11: at HOLD_LOAD an
  // empty finger stopped half way, the TPU joints push back more as they close); back to the
  // hold torque when it reaches the goal or stops on something.
  for (int k = 0; k < SERVOS_SIZE; k++) {
    if (!following[k] || holdPending[k] || carrying[k]) continue;
    u8 id = k + 1;
    int p = st.ReadPos(id);
    if (p < 0) continue;
    int dir = cmdGoal[k] > followFrom[k] ? 1 : -1;
    if ((p - followFrom[k]) * dir <= 30) continue;
    following[k] = false;
    resyncPending[k] = false;
    int next = p + dir * carrot_lead;
    if ((cmdGoal[k] - next) * dir <= 0) {
      next = cmdGoal[k];
    } else {
      carrying[k] = true;
    }
    carrotGoal[k] = next;
    u8 ids[1] = { id };
    restoreWorkTorque(1, ids);
    s16 p1[1] = { (s16)next };
    u16 v1[1] = { carrySpeed[k] ? carrySpeed[k] : (u16)2000 };
    u8 a1[1] = { carryAcc[k] };
    writeGoals(1, ids, p1, v1, a1);
    holdPending[k] = true;  // hold again when it stops (new object) or reaches the goal
    holdCheckAt[k] = millis() + 100;
    holdStable[k] = 0;
    holdLastPos[k] = -1;
    moveStartPos[k] = p;
    moveStartMs[k] = millis();
    if (hold_log) SerialBT->printf("HOLDLOG %lu follow id %d pos %d goal %d\n", millis(), id, p, cmdGoal[k]);
  }
  for (int k = 0; k < SERVOS_SIZE; k++) {
    if (!holdPending[k] || (long)(millis() - holdCheckAt[k]) < 0) continue;
    u8 id = k + 1;
    int pos = st.ReadPos(id);
    int moving = st.ReadMove(id);
    if (pos < 0 || moving < 0) continue;  // missed reply: try again at the next check
    if (holdLastPos[k] >= 0 && abs(pos - holdLastPos[k]) <= 2) {
      if (holdStable[k] < 255) holdStable[k]++;
    } else {
      holdStable[k] = 0;
    }
    holdLastPos[k] = pos;
    // "moving" is the servo's internal setpoint still travelling towards the goal, not the
    // finger moving (test 28/11, diag/old-holdlog): on an object the finger stops but the
    // setpoint runs on to the goal and moving becomes 0 only when it arrives (up to ~1.7 s).
    // The further it runs, the longer a following opposite command is delayed (setpoint comes
    // back at the commanded speed, SWEEP 28/11: ~0.8 s at 2000). So a finger is also taken as
    // blocked on an object as soon as it is still for 3 checks (~60 ms) after moving at least
    // 20 steps towards its goal. Still but further from the goal than at the start = being
    // dragged the old way after a reversal: not blocked, wait. 5 s cap (thermal safety).
    int progress = abs(cmdGoal[k] - moveStartPos[k]) - abs(cmdGoal[k] - pos);
    bool blocked = holdStable[k] >= 3 && progress > 20;
    // While the carrot is running, moving = 0 only means the setpoint caught up with the
    // carrot: not a reason to hold (only "blocked" is).
    bool done = abs(pos - cmdGoal[k]) <= 8 || (moving == 0 && !carrying[k]) || blocked || millis() - moveStartMs[k] > 5000;
    if (!done) continue;
    carrying[k] = false;
    u8 ids[1] = { id };
    // Stopped short of the goal (on an object): its internal setpoint has run on to the goal.
    // Bring the goal back to the finger so the setpoint returns there during the hold and the
    // next command is followed at once (test 28/11: otherwise the finger was dragged the old
    // way for up to 0.8 s). STOPONHIT ON: goal = reached position. OFF: 100 steps beyond it,
    // so the finger keeps pushing (with HOLD_LOAD); if the object yields or is removed the
    // finger is followed (see "Follow" above) up to the commanded goal, never beyond.
    int toGoal = cmdGoal[k] - pos;
    following[k] = false;
    if (abs(toGoal) > 8) {
      int g = pos;
      if (!stop_on_load_hit) {
        g = abs(toGoal) > 100 ? pos + (toGoal > 0 ? 100 : -100) : cmdGoal[k];
        if (abs(toGoal) > 100) {
          following[k] = true;
          followFrom[k] = pos;
        }
      }
      s16 p1[1] = { (s16)g };
      u16 v1[1] = { 3000 };
      u8 a1[1] = { 0 };
      writeGoals(1, ids, p1, v1, a1);
      // Always confirmed by a second write once the trajectory has finished (moving = 0):
      // test 29/11, the goal was ignored also when written with moving = 0 (middle finger
      // moved ~20 deg = LEAD after the object was removed with STOPONHIT ON).
      resyncPending[k] = true;
      resyncGoal[k] = g;
      resyncAt[k] = millis();
    }
    if (hold_log)
      SerialBT->printf("HOLDLOG %lu hold id %d pos %d goal %d moving %d stable %d\n", millis(), id, pos, cmdGoal[k], moving, holdStable[k]);
    applyHoldTorque(1, ids);
  }
}
