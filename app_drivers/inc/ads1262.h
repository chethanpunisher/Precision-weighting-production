/* ads1262.h */

#ifndef ADS1262_H
#define ADS1262_H

#include "main.h"

// ADS1262 Register Addresses
#define ADS1262_REG_ID        0x00
#define ADS1262_REG_POWER     0x01
#define ADS1262_REG_INTERFACE 0x02
#define ADS1262_REG_MODE0     0x03
#define ADS1262_REG_MODE1     0x04
#define ADS1262_REG_MODE2     0x05
#define ADS1262_REG_INPMUX    0x06
#define ADS1262_REG_OFCAL0    0x07
#define ADS1262_REG_OFCAL1    0x08
#define ADS1262_REG_OFCAL2    0x09
#define ADS1262_REG_FSCAL0    0x0A
#define ADS1262_REG_FSCAL1    0x0B
#define ADS1262_REG_FSCAL2    0x0C
#define ADS1262_REFMUX        0x0F

// ADS1262 Command Definitions
#define ADS1262_CMD_NOP       0x00
#define ADS1262_CMD_RESET     0x06
#define ADS1262_CMD_START1    0x08
#define ADS1262_CMD_STOP1     0x0A
#define ADS1262_CMD_RDATA1    0x12
#define ADS1262_CMD_RREG      0x20
#define ADS1262_CMD_WREG      0x40

// Data Rate (Sample Rate) codes for MODE2 register (DR[3:0])
#define ADS1262_DR_2_5SPS     0x0
#define ADS1262_DR_5SPS       0x1
#define ADS1262_DR_10SPS      0x2
#define ADS1262_DR_16_6SPS    0x3
#define ADS1262_DR_20SPS      0x4
#define ADS1262_DR_50SPS      0x5
#define ADS1262_DR_60SPS      0x6
#define ADS1262_DR_100SPS     0x7
#define ADS1262_DR_400SPS     0x8
#define ADS1262_DR_1200SPS    0x9
#define ADS1262_DR_2400SPS    0xA
#define ADS1262_DR_4800SPS    0xB
#define ADS1262_DR_7200SPS    0xC
#define ADS1262_DR_14400SPS   0xD
#define ADS1262_DR_19200SPS   0xE
#define ADS1262_DR_38400SPS   0xF

// Gain Codes for MODE2 reg
#define ADS1262_GAIN_1V      0x00
#define ADS1262_GAIN_2V      0x10
#define ADS1262_GAIN_4V      0x20
#define ADS1262_GAIN_8V      0x30
#define ADS1262_GAIN_16V     0x40
#define ADS1262_GAIN_32V     0x50

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize the ADS1262 ADC driver.
 * @param spi_id SPI ID from BSP layer (BSP_SPI_ID_1, BSP_SPI_ID_2, etc.).
 * @param cs_port GPIO port for chip select.
 * @param cs_pin GPIO pin for chip select.
 */
void ADS1262_Init(uint8_t spi_id, GPIO_TypeDef *cs_port, uint16_t cs_pin);

/**
 * @brief Read a conversion result from ADC1 (32-bit).
 * @return Signed 32-bit ADC conversion result.
 */
int32_t ADS1262_ReadADC1(void);

/**
 * @brief Change the ADC sample rate (data rate).
 * @param dr_code Data rate code (0x0 to 0xF) corresponding to ADS1262_DR_* macros.
 */
void ADS1262_SetDataRate(uint8_t dr_code);

/**
 * @brief Read the device ID register (ping).
 * @return Device ID register value (DEV_ID and REV_ID).
 */
uint8_t ADS1262_ReadID(void);

/**
 * @brief Send the START1 command to begin continuous conversions.
 */
void ADS1262_StartADC(void);

/**
 * @brief Send the STOP1 command to stop conversions.
 */
void ADS1262_StopADC(void);

/**
 * @brief set programmable gain for ads1262.
 */
void ADS1262_SetGain(uint8_t gain_code);

#ifdef __cplusplus
}
#endif

#endif  // ADS1262_H
