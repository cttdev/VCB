#ifndef EPROP_H
#define EPROP_H

#include "main.h"

#if defined( __ICCARM__ )
  #define DMA_BUFFER \
      _Pragma("location=\".dma_buffer\"")
#else
  #define DMA_BUFFER \
      __attribute__((section(".dma_buffer")))
#endif

class EProp {
  public:
    void init(
      UART_HandleTypeDef* huart
    );

    
    void sendThrottleCommand(float rightValue, float leftValue);
  
  private:
    UART_HandleTypeDef* huart_;
};

#endif /* EPROP_H */
