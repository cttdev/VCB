/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "crsf.h"
#include "mcb.h"
#include "eprop.h"
#include "sm.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define TX_BUF_SIZE 256

#define ADC_REF_VOLTAGE 3.3f
#define ADC_HALF_VALUE 32768.0f // 16 bit
#define BUS_VOLTAGE_SCALAR 28.2727f // (30 + 30 + 2.2) / 2.2

// Thruster startup timing and voltage thresholds
#define STARTUP_WAIT_TIME_MS 500
#define STARTUP_HSC_VOLTAGE_CHECK_MS 10
#define STARTUP_MIN_BUS_VOLTAGE 40.0f

// Contactor monitoring timeout
#define CONTACTOR_CLOSE_TIMEOUT_MS 1000

// Charge button hold time to reset from FAULT
#define CHARGE_BUTTON_HOLD_TIME_MS 1000
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#if defined( __ICCARM__ )
  #define DMA_BUFFER \
      _Pragma("location=\".dma_buffer\"")
#else
  #define DMA_BUFFER \
      __attribute__((section(".dma_buffer")))
#endif
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart4;
UART_HandleTypeDef huart5;
UART_HandleTypeDef huart7;
UART_HandleTypeDef huart9;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_uart4_tx;
DMA_HandleTypeDef hdma_usart2_rx;

/* USER CODE BEGIN PV */
CRSF crsf;

MCB lars_mcb;
MCB reel_mcb;

EProp eprop;

StateMachine thrusterStateMachine;
StateMachine auxStateMachine;

uint8_t lars_state = 0;
uint8_t reel_state = 0;
float speed = 0;

bool thruster_enable = false;
bool aux_enable = false;

bool charge = false;

bool startup = false;

uint32_t lscStartTime = 0;
uint32_t hscStartTime = 0;

float throttle = 0;
float steer = 0;

float eprop_throttle = 0;
float eprop_steer = 0;

bool estop = false;
bool tsms = false;

DMA_BUFFER uint16_t adc_value = 0;
float bus_voltage = 0;

DMA_BUFFER uint8_t dma_tx_buffer[TX_BUF_SIZE]; // Persistent buffer for DMA transmissions
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_UART4_Init(void);
static void MX_UART5_Init(void);
static void MX_UART7_Init(void);
static void MX_UART9_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

enum ThrusterState
{
  THRUSTER_STATE_FAULT = 0,
  THRUSTER_STATE_IDLE,
  THRUSTER_STATE_STARTUP_LSC,
  THRUSTER_STATE_STARTUP_WAIT,
  THRUSTER_STATE_STARTUP_HSC,
  THRUSTER_STATE_RUN,
  THRUSTER_STATE_COUNT
};

enum AuxState
{
  AUX_STATE_FAULT = 0,
  AUX_STATE_IDLE,
  AUX_STATE_RUN,
  AUX_STATE_COUNT
};

static constexpr uint32_t RC_PACKET_TIMEOUT_MS = 500;

enum ContactorState
{
  CONTACTOR_OPEN = 0,
  CONTACTOR_CLOSED = 1
};

static void Thruster_FaultAction(void* context);
static std::uint8_t Thruster_FaultTransition(void* context);
static void Thruster_IdleAction(void* context);
static std::uint8_t Thruster_IdleTransition(void* context);
static void Thruster_StartupLscAction(void* context);
static std::uint8_t Thruster_StartupLscTransition(void* context);
static void Thruster_StartupWaitAction(void* context);
static std::uint8_t Thruster_StartupWaitTransition(void* context);
static void Thruster_StartupHscAction(void* context);
static std::uint8_t Thruster_StartupHscTransition(void* context);
static void Thruster_RunAction(void* context);
static std::uint8_t Thruster_RunTransition(void* context);

static void Aux_FaultAction(void* context);
static std::uint8_t Aux_FaultTransition(void* context);
static void Aux_IdleAction(void* context);
static std::uint8_t Aux_IdleTransition(void* context);
static void Aux_RunAction(void* context);
static std::uint8_t Aux_RunTransition(void* context);

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_UART4_Init();
  MX_UART5_Init();
  MX_UART7_Init();
  MX_UART9_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_ADC1_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  // Start TIM3 to generate PWM signals for RGB LED control
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1); // Start PWM on TIM3 Channel 1 (Red LED)`
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2); // Start PWM on TIM3 Channel 2 (Green LED)
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3); // Start PWM on TIM3 Channel 3 (Blue LED)

  // Clear the DMA buffer before use
  memset(dma_tx_buffer, 0, sizeof(dma_tx_buffer));
  
  // Inatlize the bus voltage ADC and DMA
  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)&adc_value, 1);

  // Set the status light to red initially
  HAL_GPIO_WritePin(CTL3_GPIO_Port, CTL3_Pin, GPIO_PIN_SET);   // Red LED ON

  // Initialize CRSF with the UART handle
  crsf.init(&huart2);

  // Start DMA reception
  HAL_UARTEx_ReceiveToIdle_DMA(&huart2, crsf.rxData, sizeof(crsf.rxData));

  // Initialize MCBs for Lars and Reel
  lars_mcb.init(&huart7);
  reel_mcb.init(&huart3);

  // Initialize Eprop
  eprop.init(&huart5);

  // Initialize thruster state machine with FAULT, IDLE, STARTUP_LSC, STARTUP_WAIT, STARTUP_HSC, STARTUP_CHARGE, RUN states.
  thrusterStateMachine.Init(THRUSTER_STATE_FAULT, THRUSTER_STATE_COUNT, nullptr);
  thrusterStateMachine.SetStateBehavior(THRUSTER_STATE_FAULT, Thruster_FaultAction, Thruster_FaultTransition);
  thrusterStateMachine.SetStateBehavior(THRUSTER_STATE_IDLE, Thruster_IdleAction, Thruster_IdleTransition);
  thrusterStateMachine.SetStateBehavior(THRUSTER_STATE_STARTUP_LSC, Thruster_StartupLscAction, Thruster_StartupLscTransition);
  thrusterStateMachine.SetStateBehavior(THRUSTER_STATE_STARTUP_WAIT, Thruster_StartupWaitAction, Thruster_StartupWaitTransition);
  thrusterStateMachine.SetStateBehavior(THRUSTER_STATE_STARTUP_HSC, Thruster_StartupHscAction, Thruster_StartupHscTransition);
  thrusterStateMachine.SetStateBehavior(THRUSTER_STATE_RUN, Thruster_RunAction, Thruster_RunTransition);

  // Initialize aux state machine with FAULT, IDLE, RUN states.
  auxStateMachine.Init(AUX_STATE_FAULT, AUX_STATE_COUNT, nullptr);
  auxStateMachine.SetStateBehavior(AUX_STATE_FAULT, Aux_FaultAction, Aux_FaultTransition);
  auxStateMachine.SetStateBehavior(AUX_STATE_IDLE, Aux_IdleAction, Aux_IdleTransition);
  auxStateMachine.SetStateBehavior(AUX_STATE_RUN, Aux_RunAction, Aux_RunTransition);
  
  uint32_t lastTick = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // Parse the latest received CRSF packet and update RC channel data
    bool validPacket = crsf.parseLatestPacket();

    // Extract and name the channel data for easier access in state machine actions
    CRSF::RCData rcData = crsf.getRCData();

    // MIN = 191, MAX = 1792, 0 = 992
    // Throttle = 3
    // Steer = 1
    //Charge = 9
    // AUX ENABLE = 8
    // THRUST ENABLE = 5
    // SPEED = 10
    // LARS = 7
    // REEL = 6

    // 191 = FORWARD, 992 = NEUTRAL, 1792 = BACKWARD
    lars_state  = (rcData.channel_07 == 191) ? 0 : ((rcData.channel_07 == 1004) ? 1 : ((rcData.channel_07 == 1792) ? 2 : lars_state));
    reel_state  = (rcData.channel_06 == 191) ? 0 : ((rcData.channel_06 == 1004) ? 1 : ((rcData.channel_06 == 1792) ? 2 : reel_state));

    aux_enable  = (rcData.channel_08 > 992); // AUX ENABLE is active when channel 8 is above neutral
    thruster_enable = (rcData.channel_05 > 992); // THRUST ENABLE is active when channel 5 is above neutral
    charge = (rcData.channel_09 > 992);

    // Map the speed and thruster channels to floats from 0 to 100
    speed = (rcData.channel_10 > 992) ? ((rcData.channel_10 - 992) / 800.0f * 1.0f) : 0; // Speed is mapped from channel 10
    
    // Throttle is mapped from channel 3, Steer is mapped from channel 1, both from -100 to 100
    throttle = (rcData.channel_03 > 992) ? ((rcData.channel_03 - 992) / 800.0f * 1.0f) : 0; // Throttle is mapped from channel 3
    // steer = (rcData.channel_01 - 992) / 800.0f * 1.0f; // Steer is mapped from channel 1, with 992 as neutral

    // Map channel 2 to -1.0 to 1.0 for eprop_throttle
    eprop_throttle = (rcData.channel_02 - 992) / 800.0f * 1.0f;
    
    // Map channel 1 from -1.0 to 1.0 for eprop_steer
    eprop_steer = (rcData.channel_01 - 992) / 800.0f * 1.0f;

    // Monitor the estop and TSMS
    estop = HAL_GPIO_ReadPin(SDN_ESTOP_OUT_SENSE_GPIO_Port, SDN_ESTOP_OUT_SENSE_Pin) == GPIO_PIN_SET;
    tsms = HAL_GPIO_ReadPin(SDN_TSMS_OUT_SENSE_GPIO_Port, SDN_TSMS_OUT_SENSE_Pin) == GPIO_PIN_SET;

    // Monitor the bus voltage (adc value is for a differential reading from ref to -ref)
    bus_voltage = ((static_cast<float>(adc_value) - ADC_HALF_VALUE) / ADC_HALF_VALUE) * ADC_REF_VOLTAGE * BUS_VOLTAGE_SCALAR;

    // Check if thruster_enable is released - force to IDLE if in any startup or run state
    if (!thruster_enable && (thrusterStateMachine.GetState() != THRUSTER_STATE_FAULT && thrusterStateMachine.GetState() != THRUSTER_STATE_IDLE)) {
      printf("THRUSTER: thruster_enable released, forcing to IDLE\r\n");
      // Turn off control pins
      HAL_GPIO_WritePin(GPIOD, LSC_CONTROL_Pin, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(GPIOD, HSC_CONTROL_Pin, GPIO_PIN_RESET);
      thrusterStateMachine.ForceState(THRUSTER_STATE_IDLE);
    }

    // Watchdog: If no CRSF packet received within the timeout, transition to FAULT states
    if ((HAL_GetTick() - crsf.getLastPacketTick()) > RC_PACKET_TIMEOUT_MS) {
      printf("RC packet timeout detected. No valid CRSF packet received in the last %lu ms.\r\n", RC_PACKET_TIMEOUT_MS);
      thrusterStateMachine.ForceState(THRUSTER_STATE_FAULT);
      auxStateMachine.ForceState(AUX_STATE_FAULT);
    } else if (validPacket) {
      // If we are in the FAULT state but now receiving valid packets, require charge button hold to recover
      static uint32_t watchdogRecoveryHoldTime = 0;
      bool thrusterInFault = (thrusterStateMachine.GetState() == THRUSTER_STATE_FAULT);
      bool auxInFault = (auxStateMachine.GetState() == AUX_STATE_FAULT);

      if (thrusterInFault || auxInFault) {
        if (charge) {
          if (watchdogRecoveryHoldTime == 0) {
            watchdogRecoveryHoldTime = HAL_GetTick();
            printf("WATCHDOG RECOVERY: Charge button pressed, holding to recover from FAULT...\r\n");
          }
          if ((HAL_GetTick() - watchdogRecoveryHoldTime) >= CHARGE_BUTTON_HOLD_TIME_MS) {
            printf("WATCHDOG RECOVERY: Charge button held for %ums, recovering both state machines to IDLE.\r\n", CHARGE_BUTTON_HOLD_TIME_MS);
            thrusterStateMachine.ForceState(THRUSTER_STATE_IDLE);
            auxStateMachine.ForceState(AUX_STATE_IDLE);
            watchdogRecoveryHoldTime = 0;
          }
        } else {
          if (watchdogRecoveryHoldTime != 0) {
            uint32_t heldFor = HAL_GetTick() - watchdogRecoveryHoldTime;
            if (heldFor < CHARGE_BUTTON_HOLD_TIME_MS) {
              printf("WATCHDOG RECOVERY: Charge button released after %lums (need %ums to recover).\r\n", heldFor, CHARGE_BUTTON_HOLD_TIME_MS);
            }
            watchdogRecoveryHoldTime = 0;
          }
        }
      } else {
        // Not in FAULT, reset timer if it was set
        if (watchdogRecoveryHoldTime != 0) {
          watchdogRecoveryHoldTime = 0;
        }
      }
    }

    // Charge button hold to reset from FAULT: require holding for 1 second
    static uint32_t chargeHoldTime = 0;
    bool thrusterInFault = (thrusterStateMachine.GetState() == THRUSTER_STATE_FAULT);
    bool auxInFault = (auxStateMachine.GetState() == AUX_STATE_FAULT);

    if ((thrusterInFault || auxInFault) && charge)
    {
      // Charge button is pressed and either state machine is in FAULT
      if (chargeHoldTime == 0)
      {
        chargeHoldTime = HAL_GetTick();
        printf("FAULT RESET: Charge button pressed, holding to reset...\r\n");
      }

      // Check if held for required time
      if ((HAL_GetTick() - chargeHoldTime) >= CHARGE_BUTTON_HOLD_TIME_MS)
      {
        printf("FAULT RESET: Charge button held for %ums, resetting both state machines to IDLE.\r\n", CHARGE_BUTTON_HOLD_TIME_MS);
        thrusterStateMachine.ForceState(THRUSTER_STATE_IDLE);
        auxStateMachine.ForceState(AUX_STATE_IDLE);
        chargeHoldTime = 0; // Reset hold timer
      }
    }
    else
    {
      // Charge button released or no FAULT state
      if (chargeHoldTime != 0 && !(thrusterInFault || auxInFault))
      {
        chargeHoldTime = 0; // Reset hold timer if we're no longer in FAULT
      }
      else if (chargeHoldTime != 0 && !charge)
      {
        // Charge button was released before hold time reached - reset and don't reset machines
        uint32_t heldFor = HAL_GetTick() - chargeHoldTime;
        if (heldFor < CHARGE_BUTTON_HOLD_TIME_MS)
        {
          printf("FAULT RESET: Charge button released after %lums (need %ums to reset).\r\n", heldFor, CHARGE_BUTTON_HOLD_TIME_MS);
        }
        chargeHoldTime = 0; // Reset hold timer
      }
    }

    // Centralized LED control logic
    static uint8_t slowBlinkCounter = 0;   // 0-9: ON during 0-4, OFF during 5-9 (200ms period)
    static uint8_t fastBlinkCounter = 0;   // 0-4: ON during 0-2, OFF during 3-4 (100ms period)
    
    slowBlinkCounter = (slowBlinkCounter + 1) % 10;
    fastBlinkCounter = (fastBlinkCounter + 1) % 5;
    
    bool slowBlinkedOn = (slowBlinkCounter < 5);
    bool fastBlinkedOn = (fastBlinkCounter < 3);

    // Check if EITHER state machine is in FAULT
    if (thrusterStateMachine.GetState() == THRUSTER_STATE_FAULT || auxStateMachine.GetState() == AUX_STATE_FAULT)
    {
      // RED LED solid ON
      HAL_GPIO_WritePin(GPIOC, CTL3_Pin, GPIO_PIN_SET);
      HAL_GPIO_WritePin(GPIOC, CTL2_Pin, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(GPIOD, CTL1_Pin, GPIO_PIN_RESET);
    }
    else
    {
      // No FAULT, turn RED off
      HAL_GPIO_WritePin(GPIOC, CTL3_Pin, GPIO_PIN_RESET);

      // Handle THRUSTER LED (CTL_2 = ORANGE)
      uint8_t thrusterState = thrusterStateMachine.GetState();
      if (thrusterState == THRUSTER_STATE_IDLE)
      {
        // Solid ORANGE
        HAL_GPIO_WritePin(GPIOC, CTL2_Pin, GPIO_PIN_SET);
      }
      else if (thrusterState == THRUSTER_STATE_STARTUP_LSC ||
               thrusterState == THRUSTER_STATE_STARTUP_WAIT ||
               thrusterState == THRUSTER_STATE_STARTUP_HSC)
      {
        // Fast blinking ORANGE (100ms period)
        HAL_GPIO_WritePin(GPIOC, CTL2_Pin, fastBlinkedOn ? GPIO_PIN_SET : GPIO_PIN_RESET);
      }
      else if (thrusterState == THRUSTER_STATE_RUN)
      {
        // Slow blinking ORANGE (200ms period)
        HAL_GPIO_WritePin(GPIOC, CTL2_Pin, slowBlinkedOn ? GPIO_PIN_SET : GPIO_PIN_RESET);
      }
      else
      {
        // Unknown state, turn off
        HAL_GPIO_WritePin(GPIOC, CTL2_Pin, GPIO_PIN_RESET);
      }

      // Handle AUX LED (CTL_1 = GREEN)
      uint8_t auxState = auxStateMachine.GetState();
      if (auxState == AUX_STATE_IDLE)
      {
        // Solid GREEN
        HAL_GPIO_WritePin(GPIOD, CTL1_Pin, GPIO_PIN_SET);
      }
      else if (auxState == AUX_STATE_RUN)
      {
        // Slow blinking GREEN (200ms period)
        HAL_GPIO_WritePin(GPIOD, CTL1_Pin, slowBlinkedOn ? GPIO_PIN_SET : GPIO_PIN_RESET);
      }
      else
      {
        // Unknown state, turn off
        HAL_GPIO_WritePin(GPIOD, CTL1_Pin, GPIO_PIN_RESET);
      }
    }

    thrusterStateMachine.Update();
    auxStateMachine.Update();

    // Loop Timer
    HAL_Delay(15);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = 64;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = 50;
  RCC_OscInitStruct.PLL.PLLP = 5;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_ADC|RCC_PERIPHCLK_UART5
                              |RCC_PERIPHCLK_USART1|RCC_PERIPHCLK_UART9
                              |RCC_PERIPHCLK_UART7|RCC_PERIPHCLK_UART4
                              |RCC_PERIPHCLK_USART2|RCC_PERIPHCLK_USART3;
  PeriphClkInitStruct.PLL2.PLL2M = 5;
  PeriphClkInitStruct.PLL2.PLL2N = 25;
  PeriphClkInitStruct.PLL2.PLL2P = 10;
  PeriphClkInitStruct.PLL2.PLL2Q = 10;
  PeriphClkInitStruct.PLL2.PLL2R = 2;
  PeriphClkInitStruct.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_3;
  PeriphClkInitStruct.PLL2.PLL2VCOSEL = RCC_PLL2VCOWIDE;
  PeriphClkInitStruct.PLL2.PLL2FRACN = 0;
  PeriphClkInitStruct.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_PLL2;
  PeriphClkInitStruct.Usart16ClockSelection = RCC_USART16910CLKSOURCE_PLL2;
  PeriphClkInitStruct.AdcClockSelection = RCC_ADCCLKSOURCE_PLL2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV8;
  hadc1.Init.Resolution = ADC_RESOLUTION_16B;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DMA_CIRCULAR;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
  hadc1.Init.OversamplingMode = DISABLE;
  hadc1.Init.Oversampling.Ratio = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  sConfig.SingleDiff = ADC_DIFFERENTIAL_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  sConfig.OffsetSignedSaturation = DISABLE;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief UART4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART4_Init(void)
{

  /* USER CODE BEGIN UART4_Init 0 */

  /* USER CODE END UART4_Init 0 */

  /* USER CODE BEGIN UART4_Init 1 */

  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 115200;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  huart4.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart4.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart4.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart4, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart4, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */

  /* USER CODE END UART4_Init 2 */

}

/**
  * @brief UART5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART5_Init(void)
{

  /* USER CODE BEGIN UART5_Init 0 */

  /* USER CODE END UART5_Init 0 */

  /* USER CODE BEGIN UART5_Init 1 */

  /* USER CODE END UART5_Init 1 */
  huart5.Instance = UART5;
  huart5.Init.BaudRate = 38400;
  huart5.Init.WordLength = UART_WORDLENGTH_8B;
  huart5.Init.StopBits = UART_STOPBITS_1;
  huart5.Init.Parity = UART_PARITY_NONE;
  huart5.Init.Mode = UART_MODE_TX_RX;
  huart5.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart5.Init.OverSampling = UART_OVERSAMPLING_16;
  huart5.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart5.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart5.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_RS485Ex_Init(&huart5, UART_DE_POLARITY_HIGH, 1, 1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart5, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart5, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart5) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART5_Init 2 */

  /* USER CODE END UART5_Init 2 */

}

/**
  * @brief UART7 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART7_Init(void)
{

  /* USER CODE BEGIN UART7_Init 0 */

  /* USER CODE END UART7_Init 0 */

  /* USER CODE BEGIN UART7_Init 1 */

  /* USER CODE END UART7_Init 1 */
  huart7.Instance = UART7;
  huart7.Init.BaudRate = 115200;
  huart7.Init.WordLength = UART_WORDLENGTH_8B;
  huart7.Init.StopBits = UART_STOPBITS_1;
  huart7.Init.Parity = UART_PARITY_NONE;
  huart7.Init.Mode = UART_MODE_TX_RX;
  huart7.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart7.Init.OverSampling = UART_OVERSAMPLING_16;
  huart7.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart7.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart7.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_RS485Ex_Init(&huart7, UART_DE_POLARITY_HIGH, 1, 1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart7, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart7, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart7) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART7_Init 2 */

  /* USER CODE END UART7_Init 2 */

}

/**
  * @brief UART9 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART9_Init(void)
{

  /* USER CODE BEGIN UART9_Init 0 */

  /* USER CODE END UART9_Init 0 */

  /* USER CODE BEGIN UART9_Init 1 */

  /* USER CODE END UART9_Init 1 */
  huart9.Instance = UART9;
  huart9.Init.BaudRate = 115200;
  huart9.Init.WordLength = UART_WORDLENGTH_8B;
  huart9.Init.StopBits = UART_STOPBITS_1;
  huart9.Init.Parity = UART_PARITY_NONE;
  huart9.Init.Mode = UART_MODE_TX_RX;
  huart9.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart9.Init.OverSampling = UART_OVERSAMPLING_16;
  huart9.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart9.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart9.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_RS485Ex_Init(&huart9, UART_DE_POLARITY_HIGH, 0, 0) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart9, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart9, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart9) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART9_Init 2 */

  /* USER CODE END UART9_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_RS485Ex_Init(&huart1, UART_DE_POLARITY_HIGH, 0, 0) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 416666;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_RS485Ex_Init(&huart3, UART_DE_POLARITY_HIGH, 1, 1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
  /* DMA1_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SENSE_N_GPIO_Port, SENSE_N_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, CTL4_Pin|CTL3_Pin|CTL2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, CTL1_Pin|LSC_CONTROL_Pin|HSC_CONTROL_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : SENSE_N_Pin */
  GPIO_InitStruct.Pin = SENSE_N_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SENSE_N_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : SDN_ESTOP_OUT_SENSE_Pin SDN_TSMS_OUT_SENSE_Pin */
  GPIO_InitStruct.Pin = SDN_ESTOP_OUT_SENSE_Pin|SDN_TSMS_OUT_SENSE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : CTL4_Pin CTL3_Pin CTL2_Pin */
  GPIO_InitStruct.Pin = CTL4_Pin|CTL3_Pin|CTL2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : CTL1_Pin LSC_CONTROL_Pin HSC_CONTROL_Pin */
  GPIO_InitStruct.Pin = CTL1_Pin|LSC_CONTROL_Pin|HSC_CONTROL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : HSI_3_3_Pin LSI_3_3_Pin */
  GPIO_InitStruct.Pin = HSI_3_3_Pin|LSI_3_3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

static void Thruster_FaultAction(void* context)
{
  (void)context;
  printf("THRUSTER FAULT: Entered FAULT state\r\n");
}

static std::uint8_t Thruster_FaultTransition(void* context)
{
  (void)context;
  
  return THRUSTER_STATE_FAULT;
}

static void Thruster_IdleAction(void* context)
{
  (void)context;
  // Ensure control pins are off in IDLE state
  HAL_GPIO_WritePin(GPIOD, LSC_CONTROL_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOD, HSC_CONTROL_Pin, GPIO_PIN_RESET);

  // printf("THRUSTER IDLE: Control pins off, waiting for charge button\r\n");
}

static std::uint8_t Thruster_IdleTransition(void* context)
{
  (void)context;
  // When thruster_enable is set, allow charge button to transition to STARTUP_LSC
  // But only if bus voltage is safe (< 5V)
  if (thruster_enable && charge && bus_voltage < 5.0f)
  {
    printf("THRUSTER IDLE: Charge button pressed with thruster_enable active, transitioning to STARTUP_LSC\r\n");
    return THRUSTER_STATE_STARTUP_LSC;
  }

  return THRUSTER_STATE_IDLE;
}

static void Thruster_StartupLscAction(void* context)
{
  (void)context;
  // Control pin will be set in transition after checks
  printf("THRUSTER STARTUP_LSC: Preparing to close LSC contactor\r\n");
}

static std::uint8_t Thruster_StartupLscTransition(void* context)
{
  (void)context;
  
  // Check that LSI pin is RESET before starting (contactor should be open)
  GPIO_PinState lsiState = HAL_GPIO_ReadPin(LSI_3_3_GPIO_Port, LSI_3_3_Pin);
  if ((lsiState != GPIO_PIN_SET) && (lscStartTime == 0))
  {
    printf("THRUSTER STARTUP_LSC: LSI pin is not SET before starting, contactor may already be closed, faulting\r\n");
    HAL_GPIO_WritePin(GPIOD, LSC_CONTROL_Pin, GPIO_PIN_RESET);
    lscStartTime = 0;
    return THRUSTER_STATE_FAULT;
  }
  
  // Initialize timer on first entry and set control pin after check
  if (lscStartTime == 0)
  {
    HAL_GPIO_WritePin(GPIOD, LSC_CONTROL_Pin, GPIO_PIN_SET);
    lscStartTime = HAL_GetTick();
    printf("THRUSTER STARTUP_LSC: LSI check passed, energized LSC_CONTROL, monitoring LSI pin...\r\n");
    return THRUSTER_STATE_STARTUP_LSC;
  }
  
  // Check if LSI pin is high (contactor closed)
  lsiState = HAL_GPIO_ReadPin(LSI_3_3_GPIO_Port, LSI_3_3_Pin);
  if (lsiState == GPIO_PIN_RESET)
  {
    printf("THRUSTER STARTUP_LSC: LSI pin detected LOW, contactor closed\r\n");
    lscStartTime = 0; // Reset for next startup
    return THRUSTER_STATE_STARTUP_WAIT;
  }
  
  // Check for timeout
  if ((HAL_GetTick() - lscStartTime) >= CONTACTOR_CLOSE_TIMEOUT_MS)
  {
    printf("THRUSTER STARTUP_LSC: LSI pin timeout - contactor failed to close, transitioning to FAULT\r\n");
    HAL_GPIO_WritePin(GPIOD, LSC_CONTROL_Pin, GPIO_PIN_RESET);
    lscStartTime = 0; // Reset for next startup
    return THRUSTER_STATE_FAULT;
  }
  
  return THRUSTER_STATE_STARTUP_LSC;
}

static void Thruster_StartupWaitAction(void* context)
{
  (void)context;
  // Waiting state - no action needed, transition will handle timing
  printf("THRUSTER STARTUP_WAIT: Waiting 500ms...\r\n");
}

static std::uint8_t Thruster_StartupWaitTransition(void* context)
{
  (void)context;
  static uint32_t waitStartTime = 0;
  
  // Initialize timer on first entry
  if (waitStartTime == 0)
  {
    waitStartTime = HAL_GetTick();
  }
  
  // Wait for configured time, then transition to STARTUP_HSC
  if ((HAL_GetTick() - waitStartTime) >= STARTUP_WAIT_TIME_MS)
  {
    waitStartTime = 0; // Reset for next time
    return THRUSTER_STATE_STARTUP_HSC;
  }
  
  return THRUSTER_STATE_STARTUP_WAIT;
}

static void Thruster_StartupHscAction(void* context)
{
  (void)context;
  // Control pin will be set in transition after checks
  printf("THRUSTER STARTUP_HSC: Preparing to close HSC contactor\r\n");
}

static std::uint8_t Thruster_StartupHscTransition(void* context)
{
  (void)context;
  static bool hsiConfirmed = false;
  
  // Check that HSI pin is RESET before starting (contactor should be open)
  GPIO_PinState hsiState = HAL_GPIO_ReadPin(HSI_3_3_GPIO_Port, HSI_3_3_Pin);
  if ((hsiState != GPIO_PIN_SET) && (hscStartTime == 0))
  {
    printf("THRUSTER STARTUP_HSC: HSI pin is not SET before starting, contactor may already be closed, faulting\r\n");
    HAL_GPIO_WritePin(GPIOD, HSC_CONTROL_Pin, GPIO_PIN_RESET);
    hscStartTime = 0;
    hsiConfirmed = false;
    return THRUSTER_STATE_FAULT;
  }
  
  // Initialize timer on first entry and set control pin after check
  if (hscStartTime == 0)
  {
    HAL_GPIO_WritePin(GPIOD, HSC_CONTROL_Pin, GPIO_PIN_SET);
    hscStartTime = HAL_GetTick();
    hsiConfirmed = false;
    printf("THRUSTER STARTUP_HSC: HSI check passed, energized HSC_CONTROL, monitoring HSI pin...\r\n");
    return THRUSTER_STATE_STARTUP_HSC;
  }
  
  // Check if HSI pin is high (contactor closed)
  hsiState = HAL_GPIO_ReadPin(HSI_3_3_GPIO_Port, HSI_3_3_Pin);
  
  // Wait for HSI to go HIGH
  if (!hsiConfirmed)
  {
    if (hsiState == GPIO_PIN_RESET)
    {
      printf("THRUSTER STARTUP_HSC: HSI pin detected LOW, contactor closed\r\n");
      hsiConfirmed = true;
      hscStartTime = HAL_GetTick(); // Restart timer for voltage check
    }
    // Check for contactor close timeout
    else if ((HAL_GetTick() - hscStartTime) >= CONTACTOR_CLOSE_TIMEOUT_MS)
    {
      printf("THRUSTER STARTUP_HSC: HSI pin timeout - contactor failed to close, transitioning to FAULT\r\n");
      HAL_GPIO_WritePin(GPIOD, LSC_CONTROL_Pin, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(GPIOD, HSC_CONTROL_Pin, GPIO_PIN_RESET);
      hscStartTime = 0; // Reset for next startup
      hsiConfirmed = false;
      return THRUSTER_STATE_FAULT;
    }
    return THRUSTER_STATE_STARTUP_HSC;
  }
  
  // HSI is confirmed high, now check voltage after configured time
  if (((HAL_GetTick() - hscStartTime) >= STARTUP_HSC_VOLTAGE_CHECK_MS) && hsiConfirmed)
  {
    hscStartTime = 0; // Reset for next time
    hsiConfirmed = false;
    
    if (bus_voltage >= STARTUP_MIN_BUS_VOLTAGE)
    {
      printf("THRUSTER STARTUP_HSC: Bus voltage %.2fV >= %.1fV, transitioning to RUN\r\n", bus_voltage, STARTUP_MIN_BUS_VOLTAGE);
      return THRUSTER_STATE_RUN;
    }
    else
    {
      printf("THRUSTER STARTUP_HSC: Bus voltage %.2fV < %.1fV after %ums, transitioning to FAULT\r\n", bus_voltage, STARTUP_MIN_BUS_VOLTAGE, STARTUP_HSC_VOLTAGE_CHECK_MS);
      // Turn off control pins when failing
      HAL_GPIO_WritePin(GPIOD, LSC_CONTROL_Pin, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(GPIOD, HSC_CONTROL_Pin, GPIO_PIN_RESET);
      return THRUSTER_STATE_FAULT;
    }
  }
  
  return THRUSTER_STATE_STARTUP_HSC;
}

static void Thruster_RunAction(void* context)
{
  (void)context;
  // In RUN state, maintain high voltage bus
  printf("THRUSTER RUN: Maintaining high voltage bus at %.2fV\r\n", bus_voltage);

  // Compute mixer command from throttle and steer value sboth between 1.0 and -1.0
  float mixer_left = eprop_throttle - eprop_steer;
  float mixer_right = eprop_throttle + eprop_steer;

  // Send command to the Eprop
  eprop.sendThrottleCommand(mixer_left, mixer_right); // Scale throttle to 0-10% for testing
}

static std::uint8_t Thruster_RunTransition(void* context)
{
  (void)context;
  return THRUSTER_STATE_RUN;
}

static void Aux_FaultAction(void* context)
{
  (void)context;
  printf("AUX FAULT: Entered FAULT state\r\n");
}

static std::uint8_t Aux_FaultTransition(void* context)
{
  (void)context;
  // FAULT state: stay in FAULT until aux_enable is false (user resets it)
  // Once aux_enable is toggled off, we can transition to IDLE on next enable
  // printf("AUX FAULT: aux_enable is %s. Waiting for aux_enable to be deactivated to reset fault.\r\n", aux_enable ? "ACTIVE" : "INACTIVE");
  if (!aux_enable)
  {
    return AUX_STATE_IDLE;
  }
  return AUX_STATE_FAULT;
}

static void Aux_IdleAction(void* context)
{
  (void)context;
  // Command the MCBs to stop in IDLE state
  lars_mcb.sendIdle();
  reel_mcb.sendIdle();
  // printf("AUX IDLE: MCBs stopped\r\n");
}

static std::uint8_t Aux_IdleTransition(void* context)
{
  (void)context;
  // IDLE state: transition to RUN if aux_enable is active
  if (aux_enable)
  {
    return AUX_STATE_RUN;
  }
  return AUX_STATE_IDLE;
}

static void Aux_RunAction(void* context)
{
  (void)context;
  
  // RUN state: send commands to lars_mcb and reel_mcb based on state and speed
  printf("AUX RUN: aux_enable is %s. Commanding MCBs with speed %.2f. LARS state: %d, REEL state: %d\r\n", aux_enable ? "ACTIVE" : "INACTIVE", speed, lars_state, reel_state);
  // Command lars_mcb based on lars_state (0=FORWARD, 1=NEUTRAL, 2=BACKWARD)
  if (lars_state == 0)
  {
    lars_mcb.sendReverseCommand(speed);
  }
  else if (lars_state == 1)
  {
    lars_mcb.sendForwardCommand(0);  // Neutral: stop
  }
  else if (lars_state == 2)
  {
    lars_mcb.sendForwardCommand(speed);
  }

  // Command reel_mcb based on reel_state (0=FORWARD, 1=NEUTRAL, 2=BACKWARD)
  if (reel_state == 0)
  {
    reel_mcb.sendForwardCommand(throttle);
  }
  else if (reel_state == 1)
  {
    reel_mcb.sendForwardCommand(0);  // Neutral: stop
  }
  else if (reel_state == 2)
  {
    reel_mcb.sendReverseCommand(throttle);
  }
}

static std::uint8_t Aux_RunTransition(void* context)
{
  (void)context;
  // RUN state: return to IDLE if aux_enable is deactivated
  if (!aux_enable)
  {
    printf("AUX RUN: aux_enable is %s. Transitioning to IDLE.\r\n", aux_enable ? "ACTIVE" : "INACTIVE");
    return AUX_STATE_IDLE;
  }
  return AUX_STATE_RUN;
}

extern "C" {
  /**
    * @brief Overrides the standard _write function used by printf
    */
  int _write(int file, char *ptr, int len) {
    // Wait until the DMA is ready for the next transmission with a timeout to prevent blocking indefinitely
    uint32_t timeout = HAL_GetTick() + 100; // 100ms timeout
    while (huart4.gState != HAL_UART_STATE_READY) {
      if (HAL_GetTick() > timeout) {
        return 0; // Timeout occurred, return 0 bytes written
      }
    }

    // Copy data to a persistent buffer for the DMA controller
    int copy_len = (len < TX_BUF_SIZE) ? len : TX_BUF_SIZE;
    memcpy(dma_tx_buffer, ptr, copy_len);

    // Send the data over UART
    HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(&huart4, (uint8_t*)dma_tx_buffer, copy_len);
    return (status == HAL_OK) ? copy_len : 0; // Return number of bytes written or 0 on error
  }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
  // Process received data and reset DMA for next reception
  crsf.processReceivedData(huart, Size);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  // Handle UART errors and reset DMA for next reception
  crsf.errorHandler(huart);
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
