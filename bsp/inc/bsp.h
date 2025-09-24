#ifndef __BSP_H__
#define __BSP_H__

#include "main.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_OK 0
#define BSP_ERROR -1

#define BSP_SPI_ID_1 0
#define BSP_SPI_ID_2 1
#define BSP_SPI_ID_3 2

extern I2C_HandleTypeDef hi2c1;



int8_t BSP_Init(void);

void UART_Printf2(const char *format, ...);

void BSP_Delay(uint32_t ms);

void BSP_SPI_Write(uint8_t pid, uint8_t *txData, uint16_t size);

void BSP_SPI_Read(uint8_t pid, uint8_t *rxData, uint16_t size);

void BSP_SPI_Write_Read(uint8_t pid, uint8_t *txData, uint8_t *rxData, uint16_t size);

void BSP_ADS1262_CS_Enable(void);
void BSP_ADS1262_CS_Disable(void);

/* EXTI callback functionality removed - not present in main.c */
typedef void (*BSP_EXTI_Callback_t)(void);
int8_t BSP_EXTI_Register_PB3_Callback(BSP_EXTI_Callback_t cb);
int8_t BSP_EXTI_Register_PB4_Callback(BSP_EXTI_Callback_t cb);
int8_t BSP_EXTI_Register_PB5_Callback(BSP_EXTI_Callback_t cb);

/* UART RX callback registration (USART2) */
typedef void (*BSP_UART_RxCallback_t)(uint8_t byte);
int8_t BSP_UART2_Register_RxCallback(BSP_UART_RxCallback_t cb);

#ifdef __cplusplus
}
#endif

#endif