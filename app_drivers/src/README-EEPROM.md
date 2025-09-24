## EEPROM Driver (STM32 HAL) – Integration Guide

This driver provides simple I2C EEPROM access plus a small calibration storage helper (six `float` constants) with a validity flag stored in EEPROM.

### Files
- `Core/Inc/eeprom.h`
- `Core/Src/eeprom.c`

### Requirements
- STM32 HAL (uses `stm32fxxx_hal.h`, `HAL_I2C_Master_Transmit/Receive`, and `HAL_Delay`).
- An initialized `I2C_HandleTypeDef` for the EEPROM bus.

### Configuration (edit in `Core/Src/eeprom.c`)
- `EEPROM_I2C_ADDR`:
  - 8-bit shifted I2C address of the EEPROM. Default uses `0x50 << 1` (typical 24xx chips).
- `EEPROM_PAGE_SIZE`:
  - Page size in bytes for writes (used to avoid crossing page boundaries). Default `16`.
- Calibration storage layout (variable-length):
  - `CALIB_FLAG_ADDR` = `0x0400` (1 byte). 0x02 means calibration present; any other value means not present.
  - `CALIB_COUNT_ADDR` = `0x0401` (1 byte). N = number of floats stored.
  - `CALIB_DATA_ADDR` = `0x0402` (N floats, 4*N bytes total).

Adjust these to match your EEPROM and desired memory map.

### Public API (see `eeprom.h`)
```c
void EEPROM_Init(I2C_HandleTypeDef *i2c);

HAL_StatusTypeDef EEPROM_ReadConfigReg(uint8_t *data, uint16_t len);
HAL_StatusTypeDef EEPROM_WriteConfigReg(uint8_t wpr, uint8_t har, uint8_t sendHar);

HAL_StatusTypeDef EEPROM_WriteData(uint8_t *addr, uint8_t *data, uint16_t addr_len, uint16_t data_len);
HAL_StatusTypeDef EEPROM_ReadData(uint8_t *addr, uint8_t *data, uint16_t addr_len, uint16_t data_len);

HAL_StatusTypeDef Calibration_Save(const float constants[6]);
HAL_StatusTypeDef Calibration_Load(float constants[6], uint8_t *isValid);
HAL_StatusTypeDef Calibration_SaveN(const float *constants, uint8_t count);
HAL_StatusTypeDef Calibration_LoadN(float *constants, uint8_t maxCount, uint8_t *outCount, uint8_t *isValid);
uint8_t EEPROM_CalibrationPresent(void);
```

### Quick start
1) Add files to your project build
- CMake example:
```cmake
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Core/Src/eeprom.c
)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    Core/Inc
)
```
- STM32CubeIDE: add `eeprom.c` to your source group and `Core/Inc` to include paths.

2) Initialize in your app after HAL and I2C are set up
```c
#include "eeprom.h"

MX_I2C1_Init();
EEPROM_Init(&hi2c1);
```

3) Use the calibration helpers
```c
float cal[6];
uint8_t valid = 0;
if (Calibration_Load(cal, &valid) == HAL_OK && valid) {
    // calibration available
} else {
    // not calibrated yet
}

// To save
float newCal[6] = {1,2,3,4,5,6};
if (Calibration_Save(newCal) == HAL_OK) {
    // flag at 0x0400 set to 0x01
}

// Presence flag anytime
uint8_t present = EEPROM_CalibrationPresent(); // 1 if 0x0400 == 0x01

// Variable-length example (e.g., 9 points)
float cal9[9] = { /* ... 9 floats ... */ };
Calibration_SaveN(cal9, 9);
uint8_t outN = 0; valid = 0;
float rx[9];
if (Calibration_LoadN(rx, 9, &outN, &valid) == HAL_OK && valid) {
    // outN has the stored count
}
```

### Notes
- The driver performs paged writes and inserts a small delay (typ. 5 ms) after each page to allow the EEPROM write cycle to complete. You may shorten or replace with ACK polling if desired.
- Floats are stored as binary IEEE-754 `float` (4 bytes each). Ensure your target uses 32-bit `float`.
- If your EEPROM uses a different page size or addressing, adjust the macros accordingly.
- For robustness, consider adding a CRC and/or versioning to the calibration payload if you extend it.

### Porting tips
- If you are not on STM32F4, ensure `eeprom.h` includes the correct HAL header for your MCU family (e.g., `stm32f1xx_hal.h`).
- If your project wraps HAL in a different include (e.g., `main.h`), you can change the include in `eeprom.h` accordingly.
- `EEPROM_I2C_ADDR` expects a left-shifted 8-bit address (HAL uses this form). If you have a 7-bit address, shift it left by 1.


