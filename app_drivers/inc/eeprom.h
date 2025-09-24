#ifndef EEPROM_H
#define EEPROM_H

#include "bsp.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Public API
void EEPROM_Init(I2C_HandleTypeDef *i2c);

HAL_StatusTypeDef EEPROM_ReadConfigReg(uint8_t *data, uint16_t len);
HAL_StatusTypeDef EEPROM_WriteConfigReg(uint8_t wpr, uint8_t har, uint8_t sendHar);

HAL_StatusTypeDef EEPROM_WriteData(uint8_t *addr, uint8_t *data, uint16_t addr_len, uint16_t data_len);
HAL_StatusTypeDef EEPROM_ReadData(uint8_t *addr, uint8_t *data, uint16_t addr_len, uint16_t data_len);

HAL_StatusTypeDef Calibration_Save(const float constants[6]);
HAL_StatusTypeDef Calibration_Load(float constants[6], uint8_t *isValid);

// Variable-length calibration helpers (counted format)
HAL_StatusTypeDef Calibration_SaveN(const float *constants, uint8_t count);
HAL_StatusTypeDef Calibration_LoadN(float *constants, uint8_t maxCount, uint8_t *outCount, uint8_t *isValid);

// Returns 1 if calibration is known-present (after a successful load/save), else 0
uint8_t EEPROM_CalibrationPresent(void);

#ifdef __cplusplus
}
#endif

#endif // EEPROM_H


