#include "eeprom.h"
#include <string.h>

// STM32 HAL expects 8-bit shifted address
#define EEPROM_I2C_ADDR    (0x50U << 1)

// Calibration storage layout (variable length)
// 0x0400: flag (0x01 = present)
// 0x0401: count (N)
// 0x0402.. : N floats
#define CALIB_FLAG_ADDR     (0x0400U)
#define CALIB_COUNT_ADDR    (CALIB_FLAG_ADDR + 1U)
#define CALIB_DATA_ADDR     (CALIB_FLAG_ADDR + 2U)
#define CALIB_DONE_IDENTIFIER 0X02

// Conservative EEPROM page size for paged writes (adjust to your EEPROM)
#define EEPROM_PAGE_SIZE    (16U)

static I2C_HandleTypeDef *s_i2c = NULL;

void EEPROM_Init(I2C_HandleTypeDef *i2c)
{
    s_i2c = i2c;
}

static void UART_PrintfStub(const char *msg) {
    (void)msg;
}

HAL_StatusTypeDef EEPROM_ReadConfigReg(uint8_t *data, uint16_t len)
{
    HAL_StatusTypeDef status;
    uint8_t addr_bytes[2];

    addr_bytes[0] = 0x80;   // Bit7=1 selects config register
    addr_bytes[1] = 0x00;   // Don't care

    status = HAL_I2C_Master_Transmit(s_i2c, (EEPROM_I2C_ADDR & 0xFE), addr_bytes, 2, HAL_MAX_DELAY);
    if (status != HAL_OK)
    {
        UART_PrintfStub("EEPROM_ReadConfigReg: TX failed\r\n");
        return status;
    }

    status = HAL_I2C_Master_Receive(s_i2c, (EEPROM_I2C_ADDR | 0x01), data, len, HAL_MAX_DELAY);
    if (status != HAL_OK)
    {
        UART_PrintfStub("EEPROM_ReadConfigReg: RX failed\r\n");
        return status;
    }
    return status;
}

HAL_StatusTypeDef EEPROM_WriteConfigReg(uint8_t wpr, uint8_t har, uint8_t sendHar)
{
    HAL_StatusTypeDef status;
    uint8_t buffer[4];
    uint8_t len = 0;

    buffer[len++] = 0x80;   // config space
    buffer[len++] = 0x00;
    buffer[len++] = wpr;
    if (sendHar) {
        buffer[len++] = har;
    }

    status = HAL_I2C_Master_Transmit(s_i2c, (EEPROM_I2C_ADDR & 0xFE), buffer, 4, HAL_MAX_DELAY);
    if (status != HAL_OK)
    {
        UART_PrintfStub("EEPROM_WriteConfigReg: TX failed\r\n");
        return status;
    }
    return status;
}

HAL_StatusTypeDef EEPROM_WriteData(uint8_t *addr, uint8_t *data, uint16_t addr_len, uint16_t data_len)
{
    uint8_t buffer[2 + EEPROM_PAGE_SIZE];
    (void)addr_len; // we only support 2-byte addressing here
    buffer[0] = addr[0];
    buffer[1] = addr[1];

    // If data fits in one page, send directly; otherwise delegate to paged
    if (data_len <= EEPROM_PAGE_SIZE)
    {
        memcpy(&buffer[2], data, data_len);
        HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(s_i2c, (EEPROM_I2C_ADDR & 0xFE), buffer, (uint16_t)(2 + data_len), HAL_MAX_DELAY);
        if(status != HAL_OK) {
            UART_Printf2("EEPROM_WriteData: TX fail\r\n");
        }
        if (status == HAL_OK) { HAL_Delay(5); }
        return status;
    }

    // Fallback to paged write
    uint16_t base = ((uint16_t)addr[0] << 8) | addr[1];
    uint16_t remaining = data_len;
    const uint8_t *p = data;
    while (remaining)
    {
        uint16_t page_off = base % EEPROM_PAGE_SIZE;
        uint16_t space = EEPROM_PAGE_SIZE - page_off;
        uint16_t chunk = (remaining < space) ? remaining : space;

        buffer[0] = (uint8_t)((base >> 8) & 0xFF);
        buffer[1] = (uint8_t)(base & 0xFF);
        memcpy(&buffer[2], p, chunk);

        HAL_StatusTypeDef st = HAL_I2C_Master_Transmit(s_i2c, (EEPROM_I2C_ADDR & 0xFE), buffer, (uint16_t)(2 + chunk), HAL_MAX_DELAY);
        if (st != HAL_OK) {
            UART_Printf2("EEPROM_ReadData: TX fail\r\n");
            return st;
        }
        HAL_Delay(5);

        base += chunk; p += chunk; remaining -= chunk;
    }
    return HAL_OK;
}

HAL_StatusTypeDef EEPROM_ReadData(uint8_t *addr, uint8_t *data, uint16_t addr_len, uint16_t data_len)
{
    uint8_t buffer[2];
    (void)addr_len; // 2-byte addressing
    buffer[0] = addr[0];
    buffer[1] = addr[1];
    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit(s_i2c, (EEPROM_I2C_ADDR & 0xFE), buffer, 2, HAL_MAX_DELAY);
    if (status != HAL_OK)
    {
        UART_PrintfStub("EEPROM_ReadData: TX fail\r\n");
        return status;
    }
    status = HAL_I2C_Master_Receive(s_i2c, (EEPROM_I2C_ADDR | 0x01), data, data_len, HAL_MAX_DELAY);
    if (status != HAL_OK)
    {
        UART_PrintfStub("EEPROM_ReadData: RX fail\r\n");
        return status;
    }
    return status;
}

// --- Calibration helpers ---

static HAL_StatusTypeDef EEPROM_WriteBytesPaged(uint16_t start_addr, const uint8_t *data, uint16_t len)
{
    uint16_t remaining = len;
    uint16_t current_addr = start_addr;
    const uint8_t *current_ptr = data;
    uint8_t buffer[2 + EEPROM_PAGE_SIZE];

    while (remaining > 0)
    {
        uint16_t page_offset = current_addr % EEPROM_PAGE_SIZE;
        uint16_t space_in_page = EEPROM_PAGE_SIZE - page_offset;
        uint16_t chunk = (remaining < space_in_page) ? remaining : space_in_page;

        buffer[0] = (uint8_t)((current_addr >> 8) & 0xFF);
        buffer[1] = (uint8_t)(current_addr & 0xFF);
        memcpy(&buffer[2], current_ptr, chunk);

        HAL_StatusTypeDef txStatus = HAL_I2C_Master_Transmit(s_i2c, (EEPROM_I2C_ADDR & 0xFE), buffer, (uint16_t)(2 + chunk), HAL_MAX_DELAY);
        if (txStatus != HAL_OK)
        {
            return txStatus;
        }
        HAL_Delay(5);

        current_addr += chunk;
        current_ptr  += chunk;
        remaining    -= chunk;
    }
    return HAL_OK;
}

HAL_StatusTypeDef Calibration_Save(const float constants[6])
{
    // Back-compat fixed-6 API delegates to N=6 implementation
    HAL_StatusTypeDef st = Calibration_SaveN(constants, 6);
    if (st != HAL_OK) { return st; }
    return HAL_OK;
}

HAL_StatusTypeDef Calibration_Load(float constants[6], uint8_t *isValid)
{
    uint8_t n = 0;
    return Calibration_LoadN(constants, 6, &n, isValid);
}

uint8_t EEPROM_CalibrationPresent(void)
{
    uint8_t flag_addr[2] = { (uint8_t)((CALIB_FLAG_ADDR >> 8) & 0xFF), (uint8_t)(CALIB_FLAG_ADDR & 0xFF) };
    uint8_t flag_val = 0x00;
    if (EEPROM_ReadData(flag_addr, &flag_val, 2, 1) != HAL_OK) {
        return 0;
    }
    UART_Printf2("EEPROM_CalibrationPresent: flag_val = %d\r\n", flag_val);
    return (flag_val == CALIB_DONE_IDENTIFIER) ? 1U : 0U;
}

HAL_StatusTypeDef Calibration_SaveN(const float *constants, uint8_t count)
{
    if (count == 0) {
        // Clear flag to mark not calibrated
        uint8_t flag_addr[2] = { (uint8_t)((CALIB_FLAG_ADDR >> 8) & 0xFF), (uint8_t)(CALIB_FLAG_ADDR & 0xFF) };
        uint8_t zero = 0x00;
        return EEPROM_WriteData(flag_addr, &zero, 2, 1);
    }

    // 1) Write count
    uint8_t cnt_addr[2] = { (uint8_t)((CALIB_COUNT_ADDR >> 8) & 0xFF), (uint8_t)(CALIB_COUNT_ADDR & 0xFF) };
    HAL_StatusTypeDef st = EEPROM_WriteData(cnt_addr, &count, 2, 1);
    if (st != HAL_OK) { return st; }

    // 2) Write floats payload
    st = EEPROM_WriteBytesPaged(CALIB_DATA_ADDR, (const uint8_t *)constants, (uint16_t)((uint16_t)count * sizeof(float)));
    if (st != HAL_OK) { return st; }

    // 3) Set presence flag
    uint8_t flag_addr[2] = { (uint8_t)((CALIB_FLAG_ADDR >> 8) & 0xFF), (uint8_t)(CALIB_FLAG_ADDR & 0xFF) };
    uint8_t one = CALIB_DONE_IDENTIFIER;
    return EEPROM_WriteData(flag_addr, &one, 2, 1);
}

HAL_StatusTypeDef Calibration_LoadN(float *constants, uint8_t maxCount, uint8_t *outCount, uint8_t *isValid)
{
    if (isValid) { *isValid = 0; }
    if (outCount) { *outCount = 0; }

    // 1) Read flag
    uint8_t flag_addr[2] = { (uint8_t)((CALIB_FLAG_ADDR >> 8) & 0xFF), (uint8_t)(CALIB_FLAG_ADDR & 0xFF) };
    uint8_t flag_val = 0x00;
    HAL_StatusTypeDef st = EEPROM_ReadData(flag_addr, &flag_val, 2, 1);
    if (st != HAL_OK) { return st; }
    if (flag_val != CALIB_DONE_IDENTIFIER) { return HAL_OK; }

    // 2) Read count
    uint8_t cnt_addr[2] = { (uint8_t)((CALIB_COUNT_ADDR >> 8) & 0xFF), (uint8_t)(CALIB_COUNT_ADDR & 0xFF) };
    uint8_t count = 0;
    st = EEPROM_ReadData(cnt_addr, &count, 2, 1);
    if (st != HAL_OK) { return st; }
    if (count == 0) { return HAL_OK; }

    // 3) Read payload (cap at maxCount)
    uint8_t toRead = (count <= maxCount) ? count : maxCount;
    uint16_t bytes = (uint16_t)((uint16_t)toRead * sizeof(float));
    uint8_t data_addr[2] = { (uint8_t)((CALIB_DATA_ADDR >> 8) & 0xFF), (uint8_t)(CALIB_DATA_ADDR & 0xFF) };
    st = EEPROM_ReadData(data_addr, (uint8_t *)constants, 2, bytes);
    if (st != HAL_OK) { return st; }

    if (outCount) { *outCount = count; }
    if (isValid) { *isValid = 1; }
    return HAL_OK;
}


