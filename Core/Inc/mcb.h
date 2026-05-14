#ifndef MCB_H
#define MCB_H

#include "main.h"

#if defined( __ICCARM__ )
  #define DMA_BUFFER \
      _Pragma("location=\".dma_buffer\"")
#else
  #define DMA_BUFFER \
      __attribute__((section(".dma_buffer")))
#endif

class MCB {
  public:
    void init(
      UART_HandleTypeDef* huart
    );

    bool sendPing(void);
    
    void sendForwardCommand(float speed);
    void sendReverseCommand(float speed);

    void sendIdle(void);

    // DMA_BUFFER static uint8_t rxData[CRSF_MAX_FRAME_SIZE];
  
  private:
    UART_HandleTypeDef* huart_;

};

#endif /* MCB_H */
