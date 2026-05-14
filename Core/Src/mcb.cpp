#include "mcb.h"

// // Define the static member variable
// DMA_BUFFER uint8_t MCB::rxData[CRSF_MAX_FRAME_SIZE];

void MCB::init(UART_HandleTypeDef* huart) {
  huart_ = huart;
}

bool MCB::sendPing() {
  const char* pingMessage = "ping\n";
  HAL_UART_Transmit(huart_, (uint8_t*)pingMessage, strlen(pingMessage), HAL_MAX_DELAY);

//  // Wait for a response with recieve to idle
//    uint8_t response[100];
//    uint16_t responseLength;
//    HAL_UARTEx_ReceiveToIdle(huart_, response, sizeof(response), &responseLength, 1000);
//
//    // Process the response (for demonstration, we just print it)
//    if (strcmp((char*)response, "pong\n") == 0) {
//        return true; // Received expected response
//    }
    
    return false; // Did not receive expected response
}

void MCB::sendForwardCommand(float speed) {
  char command[50];
  snprintf(command, sizeof(command), "forward%.2f\n", speed);
  HAL_UART_Transmit(huart_, (uint8_t*)command, strlen(command), HAL_MAX_DELAY);
}

void MCB::sendReverseCommand(float speed) {
  char command[50];
  snprintf(command, sizeof(command), "reverse%.2f\n", speed);
  HAL_UART_Transmit(huart_, (uint8_t*)command, strlen(command), HAL_MAX_DELAY);
}

void MCB::sendIdle(void) {
  const char* command = "idle\n";
  HAL_UART_Transmit(huart_, (uint8_t*)command, strlen(command), HAL_MAX_DELAY);
}
