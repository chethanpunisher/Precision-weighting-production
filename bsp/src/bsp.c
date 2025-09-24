#include "bsp.h"
#include <stdarg.h>
#include <stdint.h>
#include "string.h"
#include "stdio.h"

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi2;
SPI_HandleTypeDef hspi3;

UART_HandleTypeDef huart2;
I2C_HandleTypeDef hi2c1;



/* UART2 single-byte RX buffer for interrupt-driven echo */
static volatile uint8_t uart2_rx_byte = 0;

/* UART2 RX callback (per-byte) */
static BSP_UART_RxCallback_t s_uart2_rx_cb = 0;

int8_t BSP_UART2_Register_RxCallback(BSP_UART_RxCallback_t cb)
{
  s_uart2_rx_cb = cb;
  return BSP_OK;
}

/* UART2 TX ring buffer for echo */
#define UART2_TX_BUF_SIZE 128
static uint8_t uart2_tx_buf[UART2_TX_BUF_SIZE];
static volatile uint16_t uart2_tx_head = 0;
static volatile uint16_t uart2_tx_tail = 0;
static volatile uint8_t uart2_tx_busy = 0;

static void UART2_Tx_Start(void)
{
  if (uart2_tx_busy) return;
  if (uart2_tx_head == uart2_tx_tail) return; // empty
  uart2_tx_busy = 1;
  /* Transmit directly from ring buffer to avoid using a transient local */
  HAL_UART_Transmit_IT(&huart2, &uart2_tx_buf[uart2_tx_tail], 1);
}

static void UART2_Tx_Enqueue(uint8_t b)
{
  uint16_t next_head = (uint16_t)((uart2_tx_head + 1) % UART2_TX_BUF_SIZE);
  if (next_head == uart2_tx_tail) {
    // buffer full, drop oldest to make room
    uart2_tx_tail = (uint16_t)((uart2_tx_tail + 1) % UART2_TX_BUF_SIZE);
  }
  uart2_tx_buf[uart2_tx_head] = b;
  uart2_tx_head = next_head;
}

/* EXTI callback functionality removed - not present in main.c */
/* EXTI callback storage for PB3, PB4, PB5 */
static BSP_EXTI_Callback_t s_exti_pb3_cb = 0;
static BSP_EXTI_Callback_t s_exti_pb4_cb = 0;
static BSP_EXTI_Callback_t s_exti_pb5_cb = 0;

/* Allow application to register EXTI callbacks */
int8_t BSP_EXTI_Register_PB3_Callback(BSP_EXTI_Callback_t cb)
{
  s_exti_pb3_cb = cb;
  return BSP_OK;
}

int8_t BSP_EXTI_Register_PB4_Callback(BSP_EXTI_Callback_t cb)
{
  s_exti_pb4_cb = cb;
  return BSP_OK;
}

int8_t BSP_EXTI_Register_PB5_Callback(BSP_EXTI_Callback_t cb)
{
  s_exti_pb5_cb = cb;
  return BSP_OK;
}

/* These functions can be called by HAL GPIO EXTI callback layer */
void BSP_EXTI_Invoke_PB3(void)
{
  if (s_exti_pb3_cb) { s_exti_pb3_cb(); }
}

void BSP_EXTI_Invoke_PB4(void)
{
  if (s_exti_pb4_cb) { s_exti_pb4_cb(); }
}

/* HAL EXTI hook: route PB3/PB4 to registered callbacks */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  UART_Printf2("GPIO_Pin: %d\r\n", GPIO_Pin);
  if (GPIO_Pin == GPIO_PIN_3) {
    BSP_EXTI_Invoke_PB3();
  } else if (GPIO_Pin == GPIO_PIN_4) {
    BSP_EXTI_Invoke_PB4();
  }
}

typedef struct _BSP_SPI_TypeDef
{
    int8_t isValid;
    SPI_HandleTypeDef *hspi;
}BSP_SPI_TypeDef;

BSP_SPI_TypeDef BSP_SPI[3] = {
    {.isValid = 0, .hspi = &hspi1},
    {.isValid = 0, .hspi = &hspi2},
    {.isValid = 0, .hspi = &hspi3},
};

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI2_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);


/**
  * @brief  The application entry point.
  * @retval int
  */
int8_t BSP_Init(void)
{
  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* Configure the system clock */
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_SPI2_Init();
  MX_USART2_UART_Init();
  MX_I2C1_Init();

  /* Start UART2 RX interrupt to enable echo */
  HAL_UART_Receive_IT(&huart2, (uint8_t *)&uart2_rx_byte, 1);

  return BSP_OK;
}

/**
  * @brief  Printf function using UART1
  * @param  format: format string
  * @param  ...: variable arguments
  * @retval None
  */
void UART_Printf2(const char *format, ...)
{
  char buffer[128];
  va_list args;
  va_start(args, format);
  vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);
  HAL_UART_Transmit(&huart2, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
}

/* UART RX complete callback: enqueue received byte and rearm RX */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart2)
  {
    uint8_t b = (uint8_t)uart2_rx_byte;
    /* Immediately re-arm RX interrupt for next byte to avoid gaps */
    HAL_UART_Receive_IT(&huart2, (uint8_t *)&uart2_rx_byte, 1);
    /* Invoke app RX callback, if registered (keep it lightweight/non-blocking) */
    if (s_uart2_rx_cb) { s_uart2_rx_cb(b); }
    /* Echo back */
    UART2_Tx_Enqueue(b);
    UART2_Tx_Start();
  }
}

/* UART TX complete callback: advance ring and send next if available */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart2)
  {
    if (uart2_tx_head != uart2_tx_tail) {
      // advance tail for byte just sent
      uart2_tx_tail = (uint16_t)((uart2_tx_tail + 1) % UART2_TX_BUF_SIZE);
    }
    uart2_tx_busy = 0;
    UART2_Tx_Start();
  }
}

/**
  * @brief  Delay function
  * @param  ms: delay time in milliseconds
  * @retval None
  */
void BSP_Delay(uint32_t ms)
{
  HAL_Delay(ms);
}

/**
  * @brief  Write data to SPI
  * @param  pid: SPI ID
  * @param  txData: data to write
  * @param  size: size of data to write
  * @retval None
  */
void BSP_SPI_Write(uint8_t pid, uint8_t *txData, uint16_t size)
{
  if(BSP_SPI[pid].isValid)
  {
    HAL_SPI_Transmit(BSP_SPI[pid].hspi, txData, size, HAL_MAX_DELAY);
  }
}

/**
  * @brief  Read data from SPI
  * @param  pid: SPI ID
  * @param  rxData: data to read
  * @param  size: size of data to read
  * @retval None
  */
void BSP_SPI_Read(uint8_t pid, uint8_t *rxData, uint16_t size)
{
  if(BSP_SPI[pid].isValid)
  {
    HAL_SPI_Receive(BSP_SPI[pid].hspi, rxData, size, HAL_MAX_DELAY);
  }
}


/**
  * @brief  Write and read data from SPI
  * @param  pid: SPI ID
  * @param  txData: data to write
  * @param  rxData: data to read
  * @param  size: size of data to transfer
  * @retval None
  */
void BSP_SPI_Write_Read(uint8_t pid, uint8_t *txData, uint8_t *rxData, uint16_t size)
{
  if(BSP_SPI[pid].isValid)
  {
    HAL_SPI_TransmitReceive(BSP_SPI[pid].hspi, txData, rxData, size, HAL_MAX_DELAY);
  }
}

/**
  * @brief  Enable CS for ADS1262
  * @param  None
  * @retval None
  */
void BSP_ADS1262_CS_Enable(void)
{
  HAL_GPIO_WritePin(GPIOB, ADS1262_CS_Pin, GPIO_PIN_RESET);
}

/**
  * @brief  Disable CS for ADS1262
  * @param  None
  * @retval None
  */
void BSP_ADS1262_CS_Disable(void)
{
  HAL_GPIO_WritePin(GPIOB, ADS1262_CS_Pin, GPIO_PIN_SET);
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  BSP_SPI[BSP_SPI_ID_2].isValid = 1;
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, LCD_D4_Pin|LCD_D5_Pin|LCD_D6_Pin|LCD_D7_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, ADS1262_PWDN_Pin|ADS1262_START_Pin|ADS1262_CS_Pin|LCD_R_S_Pin
                          |LCD_E_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : LCD_D4_Pin LCD_D5_Pin LCD_D6_Pin LCD_D7_Pin */
  GPIO_InitStruct.Pin = LCD_D4_Pin|LCD_D5_Pin|LCD_D6_Pin|LCD_D7_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : ADS1262_PWDN_Pin ADS1262_START_Pin ADS1262_CS_Pin LCD_R_S_Pin
                           LCD_E_Pin */
  GPIO_InitStruct.Pin = ADS1262_PWDN_Pin|ADS1262_START_Pin|ADS1262_CS_Pin|LCD_R_S_Pin
                          |LCD_E_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : ADS1262_DRDY_Pin PB3 PB4 */
  GPIO_InitStruct.Pin = ADS1262_DRDY_Pin|GPIO_PIN_3|GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PB5 */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}
/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
  static void MX_I2C1_Init(void)
  {
  
    /* USER CODE BEGIN I2C1_Init 0 */
  
    /* USER CODE END I2C1_Init 0 */
  
    /* USER CODE BEGIN I2C1_Init 1 */
  
    /* USER CODE END I2C1_Init 1 */
    hi2c1.Instance = I2C1;
    hi2c1.Init.ClockSpeed = 100000;
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
    {
      Error_Handler();
    }
    /* USER CODE BEGIN I2C1_Init 2 */
  
    /* USER CODE END I2C1_Init 2 */
  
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