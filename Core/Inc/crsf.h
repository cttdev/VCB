#ifndef CRSF_H
#define CRSF_H

#include "main.h"

#if defined( __ICCARM__ )
  #define DMA_BUFFER \
      _Pragma("location=\".dma_buffer\"")
#else
  #define DMA_BUFFER \
      __attribute__((section(".dma_buffer")))
#endif

#define CRSF_MAX_FRAME_SIZE 64
#define CRSF_MAX_FRAME_COUNT 16

class CRSF {
  public:
    void init(
      UART_HandleTypeDef* huart
    );

    struct RCData {
      uint16_t channel_01: 11;
      uint16_t channel_02: 11;
      uint16_t channel_03: 11;
      uint16_t channel_04: 11;
      uint16_t channel_05: 11;
      uint16_t channel_06: 11;
      uint16_t channel_07: 11;
      uint16_t channel_08: 11;
      uint16_t channel_09: 11;
      uint16_t channel_10: 11;
      uint16_t channel_11: 11;
      uint16_t channel_12: 11;
      uint16_t channel_13: 11;
      uint16_t channel_14: 11;
      uint16_t channel_15: 11;
      uint16_t channel_16: 11;
    };
    
    void printLatestPacket(void);
    bool parseRCChannel(uint8_t* data, uint16_t length);
    bool parseLatestPacket(void);

    void processReceivedData(UART_HandleTypeDef *huart, uint16_t Size);
    void errorHandler(UART_HandleTypeDef *huart);

    uint32_t getLastPacketTick() const;
    CRSF::RCData getRCData() const;

    DMA_BUFFER static uint8_t rxData[CRSF_MAX_FRAME_SIZE];
  
  private:
    UART_HandleTypeDef* huart_;

    uint8_t buffer[CRSF_MAX_FRAME_COUNT][CRSF_MAX_FRAME_SIZE]; // Buffer for 16 frames of 64 bytes each
    uint16_t bufferLengths[CRSF_MAX_FRAME_COUNT]; // To store the actual length of each frame
    uint16_t frameIndex = 0; // Index to track the current frame being processed
    uint32_t lastPacketTick = 0; // Timestamp of the last valid RC packet received

    RCData rcData; // Struct to hold parsed RC channel data
};

#endif /* CRSF_H */
