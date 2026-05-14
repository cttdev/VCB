#include "eprop.h"

void EProp::init(UART_HandleTypeDef* huart) {
  huart_ = huart;
}

void EProp::sendThrottleCommand(float rightValue, float leftValue) {
  float absRight = fabs(rightValue);
  float absLeft = fabs(leftValue);

  bool rightReverse = (rightValue < 0);
  bool leftReverse = (leftValue < 0);

  absRight = (absRight > 1.0f) ? 1.0f : absRight; // Clamp to max of 1.0
  absLeft = (absLeft > 1.0f) ? 1.0f : absLeft; // Clamp to max of 1.0

  // Convert float throttle values (.0 to 1.0) to uint8_t (0 to 0x7F)
  uint8_t rightCommandValue = static_cast<uint8_t>(absRight * 127);
  uint8_t leftCommandValue = static_cast<uint8_t>(absLeft * 127);

  // Construct an Eproplustion protcol converter command
  uint8_t rightCommand[8];
  rightCommand[0] = 0x28; // Head Code
  rightCommand[1] = 0x02; // Right Thruster Address
  rightCommand[2] = 0x03; // Data Length
  rightCommand[3] = 0x2C; // Throttle Command
  rightCommand[4] = rightReverse ? 0x00 : 0x01; // Direction bit in MSB
  rightCommand[5] = rightCommandValue; // Throttle value
  // Compute 1 byte checksum as XOR of bytes 2-3
  rightCommand[6] = rightCommand[2] ^ rightCommand[3] ^ rightCommand[4] ^ rightCommand[5]; // Checksum
  rightCommand[7] = 0x29; // End Code

  // Construct an Eproplustion protcol converter command
  uint8_t leftCommand[8];
  
  leftCommand[0] = 0x28; // Head Code
  leftCommand[1] = 0x01; // Left Thruster Address
  leftCommand[2] = 0x03; // Data Length
  leftCommand[3] = 0x2C; // Throttle Command
  leftCommand[4] = leftReverse ? 0x00 : 0x01; // Direction bit in MSB
  leftCommand[5] = leftCommandValue; // Throttle value

  // Compute 1 byte checksum as XOR of bytes 2-5
  leftCommand[6] = leftCommand[2] ^ leftCommand[3] ^ leftCommand[4] ^ leftCommand[5]; // Checksum
  leftCommand[7] = 0x29; // End Code
  

  // Send the commands over UART
  HAL_UART_Transmit(huart_, rightCommand, sizeof(rightCommand), HAL_MAX_DELAY);
  HAL_UART_Transmit(huart_, leftCommand, sizeof(leftCommand), HAL_MAX_DELAY);
}
