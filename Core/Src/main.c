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
#include <string.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define MODBUS_SLAVE_ADDR        0x01

#define REG_CONTROL_MODE         0x0003   /* P00.01 */
#define REG_AUX_FUNCTION         0x0033   /* P00.25 */
#define SAVE_TO_EEPROM_CMD       0x2211

#define REG_SIMULATED_IO         0x0035   /* P00.26 */
#define DI5_SRV_ON_BIT           0x0010

#define MODBUS_RESPONSE_TIMEOUT_MS   200

#define PR_MODE_VALUE             6      /* P00.01 = 6 -> PR mode */

#define PATH_BASE                 0x6200
#define PATH_STRIDE                8
#define REG_PR_TRIGGER             0x6002

#define TYPE_POSITIONING           1
#define RELATIVE_COMMAND          (1 << 6)
#define JUMP_ENABLE                (1 << 14)

#define PULSES_PER_REV             10000
#define PR_TARGET_RPM               30
#define PR_ACCEL_TIME               100
#define PR_DECEL_TIME               100
#define PR_PAUSE_MS                 200

#define NUM_PR_PATHS                16

#define VELOCITY_MODE_VALUE       1      /* P00.01 = 1 -> Velocity mode */

#define REG_VEL_SOURCE_SELECT     0x0301 /* P03.00 */
#define REG_VEL_1ST_SPEED         0x0309 /* P03.04 */
#define REG_VEL_ACCEL_TIME        0x0319 /* P03.12 */
#define REG_VEL_DECEL_TIME        0x031B /* P03.13 */

#define INTERNAL_VELOCITY_1_8     1
#define VEL_TARGET_RPM             3000
#define VEL_ACCEL_TIME             150
#define VEL_DECEL_TIME             150

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static uint8_t modbus_tx_buf[8];
static uint8_t modbus_rx_buf[8];
static char dbg_buf[96];
static const int16_t pr_sequence_deg[NUM_PR_PATHS] = {
    30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, -90, -90, -90, -90
};
volatile uint8_t stop_requested = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM6_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */


static void debug_print(const char *msg);
static uint32_t micros(void);
static void delay_us(uint32_t us);
static void rs485_set_transmit(void);
static void rs485_set_receive(void);
static uint16_t modbus_crc16(const uint8_t *buf, uint16_t len);
static uint8_t modbus_write_register(uint16_t reg_addr, int16_t value);
static uint8_t modbus_read_register(uint16_t reg_addr, int16_t *out_value);
static uint8_t modbus_write_register_retry(uint16_t reg_addr, int16_t value, uint8_t retries);
static uint8_t modbus_read_register_retry(uint16_t reg_addr, int16_t *out_value, uint8_t retries);
static int32_t deg_to_pulses(int16_t deg);
static uint8_t load_pr_path(uint8_t path_index, int16_t degrees, uint8_t next_index, uint8_t is_last);
static void setup_pr_mode(void);
static void run_pr_mode(void);
static void stop_pr_mode(void);
static void setup_velocity_mode(void);
static void run_velocity_mode(void);
static void stop_velocity_mode(void);



/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


static void debug_print(const char *msg)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)msg, (uint16_t)strlen(msg), 200);
}

static uint32_t micros(void)
{
    return __HAL_TIM_GET_COUNTER(&htim6);
}

static void delay_us(uint32_t us)
{
    uint32_t start = micros();
    while ((uint16_t)(micros() - start) < us)
    {
    }
}

static void rs485_set_transmit(void)
{
    HAL_GPIO_WritePin(DE_RE_Enable_GPIO_Port, DE_RE_Enable_Pin, GPIO_PIN_SET);
    delay_us(10);
}

static void rs485_set_receive(void)
{
    delay_us(10);
    HAL_GPIO_WritePin(DE_RE_Enable_GPIO_Port, DE_RE_Enable_Pin, GPIO_PIN_RESET);
}

static uint16_t modbus_crc16(const uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t pos = 0; pos < len; pos++)
    {
        crc ^= (uint16_t)buf[pos];
        for (uint8_t i = 0; i < 8; i++)
        {
            if (crc & 0x0001)
            {
                crc >>= 1;
                crc ^= 0xA001;
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    return crc;
}

static uint8_t modbus_write_register(uint16_t reg_addr, int16_t value)
{
    modbus_tx_buf[0] = MODBUS_SLAVE_ADDR;
    modbus_tx_buf[1] = 0x06;
    modbus_tx_buf[2] = (uint8_t)(reg_addr >> 8);
    modbus_tx_buf[3] = (uint8_t)(reg_addr & 0xFF);
    modbus_tx_buf[4] = (uint8_t)(((uint16_t)value) >> 8);
    modbus_tx_buf[5] = (uint8_t)(((uint16_t)value) & 0xFF);

    uint16_t crc = modbus_crc16(modbus_tx_buf, 6);
    modbus_tx_buf[6] = (uint8_t)(crc & 0xFF);
    modbus_tx_buf[7] = (uint8_t)(crc >> 8);

    rs485_set_transmit();
    HAL_StatusTypeDef tx_status = HAL_UART_Transmit(&huart1, modbus_tx_buf, 8, 100);
    rs485_set_receive();

    if (tx_status != HAL_OK)
    {
        return 0;
    }

    memset(modbus_rx_buf, 0, sizeof(modbus_rx_buf));
    HAL_StatusTypeDef rx_status = HAL_UART_Receive(&huart1, modbus_rx_buf, 8, MODBUS_RESPONSE_TIMEOUT_MS);

    if (rx_status != HAL_OK)
    {
        return 0;
    }

    uint16_t rx_crc_received = (uint16_t)modbus_rx_buf[6] | ((uint16_t)modbus_rx_buf[7] << 8);
    uint16_t rx_crc_calculated = modbus_crc16(modbus_rx_buf, 6);

    if (rx_crc_received != rx_crc_calculated)
    {
        return 0;
    }

    if (modbus_rx_buf[0] != MODBUS_SLAVE_ADDR || modbus_rx_buf[1] != 0x06)
    {
        return 0;
    }

    return 1;
}

static uint8_t modbus_read_register(uint16_t reg_addr, int16_t *out_value)
{
    modbus_tx_buf[0] = MODBUS_SLAVE_ADDR;
    modbus_tx_buf[1] = 0x03;
    modbus_tx_buf[2] = (uint8_t)(reg_addr >> 8);
    modbus_tx_buf[3] = (uint8_t)(reg_addr & 0xFF);
    modbus_tx_buf[4] = 0x00;
    modbus_tx_buf[5] = 0x01;

    uint16_t crc = modbus_crc16(modbus_tx_buf, 6);
    modbus_tx_buf[6] = (uint8_t)(crc & 0xFF);
    modbus_tx_buf[7] = (uint8_t)(crc >> 8);

    rs485_set_transmit();
    HAL_StatusTypeDef tx_status = HAL_UART_Transmit(&huart1, modbus_tx_buf, 8, 100);
    rs485_set_receive();

    if (tx_status != HAL_OK)
    {
        return 0;
    }

    memset(modbus_rx_buf, 0, sizeof(modbus_rx_buf));
    HAL_StatusTypeDef rx_status = HAL_UART_Receive(&huart1, modbus_rx_buf, 7, MODBUS_RESPONSE_TIMEOUT_MS);

    if (rx_status != HAL_OK)
    {
        return 0;
    }

    uint16_t rx_crc_received = (uint16_t)modbus_rx_buf[5] | ((uint16_t)modbus_rx_buf[6] << 8);
    uint16_t rx_crc_calculated = modbus_crc16(modbus_rx_buf, 5);

    if (rx_crc_received != rx_crc_calculated)
    {
        return 0;
    }

    if (modbus_rx_buf[0] != MODBUS_SLAVE_ADDR || modbus_rx_buf[1] != 0x03)
    {
        return 0;
    }

    *out_value = (int16_t)(((uint16_t)modbus_rx_buf[3] << 8) | (uint16_t)modbus_rx_buf[4]);
    return 1;
}

static uint8_t modbus_write_register_retry(uint16_t reg_addr, int16_t value, uint8_t retries)
{
    for (uint8_t attempt = 0; attempt < retries; attempt++)
    {
        if (modbus_write_register(reg_addr, value))
        {
            return 1;
        }
        HAL_Delay(50);
    }
    return 0;
}

static uint8_t modbus_read_register_retry(uint16_t reg_addr, int16_t *out_value, uint8_t retries)
{
    for (uint8_t attempt = 0; attempt < retries; attempt++)
    {
        if (modbus_read_register(reg_addr, out_value))
        {
            return 1;
        }
        HAL_Delay(50);
    }
    return 0;
}

static int32_t deg_to_pulses(int16_t deg)
{
    return (int32_t)((deg * PULSES_PER_REV) / 360);
}

static uint8_t load_pr_path(uint8_t path_index, int16_t degrees, uint8_t next_index, uint8_t is_last)
{
    uint16_t base = PATH_BASE + (path_index * PATH_STRIDE);
    int32_t pulses = deg_to_pulses(degrees);
    uint16_t high = (uint16_t)((pulses >> 16) & 0xFFFF);
    uint16_t low  = (uint16_t)(pulses & 0xFFFF);

    uint16_t mode = TYPE_POSITIONING | RELATIVE_COMMAND;
    if (!is_last)
    {
        mode |= JUMP_ENABLE | (next_index << 8);
    }

    uint8_t ok = 1;
    ok &= modbus_write_register_retry(base + 0, (int16_t)mode, 3);
    HAL_Delay(10);
    ok &= modbus_write_register_retry(base + 1, (int16_t)high, 3);
    HAL_Delay(10);
    ok &= modbus_write_register_retry(base + 2, (int16_t)low, 3);
    HAL_Delay(10);
    ok &= modbus_write_register_retry(base + 3, PR_TARGET_RPM, 3);
    HAL_Delay(10);
    ok &= modbus_write_register_retry(base + 4, PR_ACCEL_TIME, 3);
    HAL_Delay(10);
    ok &= modbus_write_register_retry(base + 5, PR_DECEL_TIME, 3);
    HAL_Delay(10);
    ok &= modbus_write_register_retry(base + 6, PR_PAUSE_MS, 3);
    HAL_Delay(10);
    return ok;
}

static void setup_pr_mode(void)
{
    int16_t current_mode = -1;
    debug_print("\r\n=== EL7-RS PR MODE SETUP ===\r\n");

    if (!modbus_read_register_retry(REG_CONTROL_MODE, &current_mode, 3))
    {
        debug_print("Could not read P00.01.\r\n");
        return;
    }
    snprintf(dbg_buf, sizeof(dbg_buf), "Current P00.01 = %d\r\n", current_mode);
    debug_print(dbg_buf);

    if (!modbus_write_register_retry(REG_CONTROL_MODE, PR_MODE_VALUE, 3))
    {
        debug_print("FAILED to write P00.01.\r\n");
        return;
    }
    debug_print("P00.01 written = 6 (PR mode).\r\n");
    HAL_Delay(200);

    if (!modbus_write_register_retry(REG_AUX_FUNCTION, SAVE_TO_EEPROM_CMD, 3))
    {
        debug_print("FAILED to save to EEPROM.\r\n");
        return;
    }
    debug_print("Saved. Now POWER-CYCLE THE DRIVE, then flash run_pr_mode().\r\n");
}

static void run_pr_mode(void)
{
    int16_t current_mode = -1;
    debug_print("\r\n=== EL7-RS 16 PR RUN ===\r\n");

    if (!modbus_read_register_retry(REG_CONTROL_MODE, &current_mode, 3))
    {
        debug_print("Could not read P00.01.\r\n");
        return;
    }
    snprintf(dbg_buf, sizeof(dbg_buf), "Current P00.01 = %d\r\n", current_mode);
    debug_print(dbg_buf);

    if (current_mode != PR_MODE_VALUE)
    {
        debug_print("WARNING: not in PR mode. Run setup_pr_mode() + power-cycle first.\r\n");
        return;
    }

    debug_print("Loading 16 PR paths...\r\n");
    for (uint8_t i = 0; i < NUM_PR_PATHS; i++)
    {
        uint8_t is_last = (i == NUM_PR_PATHS - 1);
        uint8_t next_index = is_last ? 0 : (i + 1);
        load_pr_path(i, pr_sequence_deg[i], next_index, is_last);
        snprintf(dbg_buf, sizeof(dbg_buf), "PR%d loaded (%d deg)\r\n", i, pr_sequence_deg[i]);
        debug_print(dbg_buf);
    }

    modbus_write_register_retry(REG_SIMULATED_IO, DI5_SRV_ON_BIT, 3);
    debug_print("Servo ON.\r\n");
    HAL_Delay(200);

    modbus_write_register_retry(REG_PR_TRIGGER, 0x0000, 3);
    HAL_Delay(100);
    modbus_write_register_retry(REG_PR_TRIGGER, 0x0010, 3);
    debug_print("Triggered PR0 - chain running.\r\n");
}

static void stop_pr_mode(void)
{
    debug_print("\r\n=== STOPPING PR SEQUENCE ===\r\n");
    modbus_write_register_retry(REG_PR_TRIGGER, 0x0040, 3);
    HAL_Delay(50);
    modbus_write_register_retry(REG_SIMULATED_IO, 0x0000, 3);
    debug_print("Motor stopped, servo OFF.\r\n");
}

static void setup_velocity_mode(void)
{
    int16_t current_mode = -1;
    debug_print("\r\n=== EL7-RS VELOCITY MODE SETUP ===\r\n");

    if (!modbus_read_register_retry(REG_CONTROL_MODE, &current_mode, 3))
    {
        debug_print("Could not read P00.01.\r\n");
        return;
    }
    snprintf(dbg_buf, sizeof(dbg_buf), "Current P00.01 = %d\r\n", current_mode);
    debug_print(dbg_buf);

    if (!modbus_write_register_retry(REG_CONTROL_MODE, VELOCITY_MODE_VALUE, 3))
    {
        debug_print("FAILED to write P00.01.\r\n");
        return;
    }
    debug_print("P00.01 written = 1 (Velocity mode).\r\n");
    HAL_Delay(200);

    if (!modbus_write_register_retry(REG_AUX_FUNCTION, SAVE_TO_EEPROM_CMD, 3))
    {
        debug_print("FAILED to save to EEPROM.\r\n");
        return;
    }
    debug_print("Saved. Now POWER-CYCLE THE DRIVE, then flash run_velocity_mode().\r\n");
}

static void run_velocity_mode(void)
{
    int16_t current_mode = -1;
    debug_print("\r\n=== EL7-RS VELOCITY MODE RUN ===\r\n");

    if (!modbus_read_register_retry(REG_CONTROL_MODE, &current_mode, 3))
    {
        debug_print("Could not read P00.01.\r\n");
        return;
    }
    snprintf(dbg_buf, sizeof(dbg_buf), "Current P00.01 = %d\r\n", current_mode);
    debug_print(dbg_buf);

    if (current_mode != VELOCITY_MODE_VALUE)
    {
        debug_print("WARNING: not in Velocity mode. Run setup_velocity_mode() + power-cycle first.\r\n");
        return;
    }

    debug_print("Drive confirmed in Velocity mode. Proceeding...\r\n");

    modbus_write_register_retry(REG_VEL_SOURCE_SELECT, INTERNAL_VELOCITY_1_8, 3);
    HAL_Delay(10);
    modbus_write_register_retry(REG_VEL_ACCEL_TIME, VEL_ACCEL_TIME, 3);
    HAL_Delay(10);
    modbus_write_register_retry(REG_VEL_DECEL_TIME, VEL_DECEL_TIME, 3);
    HAL_Delay(10);

    modbus_write_register_retry(REG_VEL_1ST_SPEED, VEL_TARGET_RPM, 3);
    snprintf(dbg_buf, sizeof(dbg_buf), "P03.04 (1st speed) set to %d rpm.\r\n", VEL_TARGET_RPM);
    debug_print(dbg_buf);
    HAL_Delay(10);

    modbus_write_register_retry(REG_SIMULATED_IO, DI5_SRV_ON_BIT, 3);
    debug_print("Servo ON. Motor should be ramping to target speed now.\r\n");
}

static void stop_velocity_mode(void)
{
    debug_print("\r\n=== STOPPING VELOCITY MODE ===\r\n");
    modbus_write_register_retry(REG_VEL_1ST_SPEED, 0, 3);
    HAL_Delay(300);
    modbus_write_register_retry(REG_SIMULATED_IO, 0x0000, 3);
    debug_print("Speed = 0, servo OFF.\r\n");
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == USER_BTN_Pin)
    {
        stop_requested = 1;
    }
}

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

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM6_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  HAL_TIM_Base_Start(&htim6);
  HAL_Delay(500);

  //setup_velocity_mode();
  run_velocity_mode();
  //stop_velocity_mode();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  if (stop_requested)
	  {
	      stop_requested = 0;
	      stop_velocity_mode();
	  }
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 360;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 89;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 65535;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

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
  huart1.Init.StopBits = UART_STOPBITS_2;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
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
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(DE_RE_Enable_GPIO_Port, DE_RE_Enable_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : USER_BTN_Pin */
  GPIO_InitStruct.Pin = USER_BTN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(USER_BTN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : DE_RE_Enable_Pin */
  GPIO_InitStruct.Pin = DE_RE_Enable_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(DE_RE_Enable_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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
#ifdef USE_FULL_ASSERT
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
