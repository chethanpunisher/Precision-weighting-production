/* ads1262.c */

#include "ads1262.h"
#include "bsp.h"

// Static variables to hold SPI handle and CS pin information
static uint8_t ADS1262_spi_id;
static GPIO_TypeDef *ADS1262_cs_port;
static uint16_t ADS1262_cs_pin;

// Forward declarations
static uint8_t ADS1262_ReadRegister(uint8_t reg);
static void ADS1262_WriteRegister(uint8_t reg, uint8_t value);

/**
 * @brief  Assert the ADS1262 chip select (CS) line low.
 */
static void ADS1262_CS_Enable(void) {
    BSP_ADS1262_CS_Enable();
}

/**
 * @brief  Deassert the ADS1262 chip select (CS) line high.
 */
static void ADS1262_CS_Disable(void) {
    BSP_ADS1262_CS_Disable();
}

/**
 * @brief Initialize the ADS1262 ADC driver.
 *        Configures SPI (if necessary), resets the ADC, and sets default operating mode.
 */
void ADS1262_Init(uint8_t spi_id, GPIO_TypeDef *cs_port, uint16_t cs_pin) {
    ADS1262_spi_id = spi_id;
    ADS1262_cs_port = cs_port;
    ADS1262_cs_pin = cs_pin;
    
    // Bring CS high (inactive)
    ADS1262_CS_Disable();
    
    // Reset the ADS1262 to default register settings
    uint8_t cmd = ADS1262_CMD_RESET;
    ADS1262_CS_Enable();
    BSP_SPI_Write(ADS1262_spi_id, &cmd, 1);
    ADS1262_CS_Disable();
    
    BSP_Delay(100); // Wait for reset to complete
    
    // Disable internal reference (INTREF=0) by reading POWER register, masking other bits, and setting bit 0 to 0
    uint8_t power_reg = ADS1262_ReadRegister(ADS1262_REG_POWER);
    power_reg = power_reg & 0xFE; // Mask all bits except bit 0, set bit 0 to 0 (INTREF=0)
    ADS1262_WriteRegister(ADS1262_REG_POWER, power_reg);

    uint8_t remux_data = 0x24;
    ADS1262_WriteRegister(ADS1262_REFMUX, remux_data);
}

/** 
 * @brief Read a single register from ADS1262.
 * @param reg Register address to read.
 * @return 8-bit register value.
 */
static uint8_t ADS1262_ReadRegister(uint8_t reg) {
    uint8_t cmd[2];
    cmd[0] = ADS1262_CMD_RREG | (reg & 0x1F);
    cmd[1] = 0x00; // Read 1 register
    uint8_t value = 0;
    uint8_t dummy = 0x00;
    
    ADS1262_CS_Enable();
    BSP_SPI_Write(ADS1262_spi_id, cmd, 2);
    BSP_SPI_Write_Read(ADS1262_spi_id, &dummy, &value, 1);
    ADS1262_CS_Disable();
    
    return value;
}

/**
 * @brief Write a single register on ADS1262.
 * @param reg Register address to write.
 * @param value 8-bit value to write to register.
 */
static void ADS1262_WriteRegister(uint8_t reg, uint8_t value) {
    uint8_t cmd1 = ADS1262_CMD_WREG | (reg & 0x1F);
    uint8_t cmd2 = 0x00; // Write 1 register
    
    ADS1262_CS_Enable();
    BSP_SPI_Write(ADS1262_spi_id, &cmd1, 1);
    BSP_SPI_Write(ADS1262_spi_id, &cmd2, 1);
    BSP_SPI_Write(ADS1262_spi_id, &value, 1);
    ADS1262_CS_Disable();
}

/**
 * @brief Read a conversion result from ADC1 (32-bit).
 * @return Signed 32-bit ADC conversion result.
 */
int32_t ADS1262_ReadADC1(void) {
    uint8_t cmd = ADS1262_CMD_RDATA1;
    uint8_t data[4] = {0};
    uint8_t dummy[4] = {0};
    
    ADS1262_CS_Enable();
    BSP_SPI_Write(ADS1262_spi_id, &cmd, 1);
    BSP_SPI_Write_Read(ADS1262_spi_id, dummy, data, 4);
    ADS1262_CS_Disable();
    
    int32_t result = ((int32_t)data[0] << 24) | ((int32_t)data[1] << 16) | ((int32_t)data[2] << 8) | (int32_t)data[3];
    return result;
}

/**
 * @brief Change the ADC sample rate (data rate).
 * @param dr_code Data rate code (0x0 to 0xF) corresponding to ADS1262_DR_* macros.
 */
void ADS1262_SetDataRate(uint8_t dr_code) {
    if (dr_code > 0x0F) return; // Invalid code
    uint8_t mode2 = ADS1262_ReadRegister(ADS1262_REG_MODE2);
    mode2 = (mode2 & 0xF0) | (dr_code & 0x0F);
    ADS1262_WriteRegister(ADS1262_REG_MODE2, mode2);
}

void ADS1262_SetGain(uint8_t gain_code) {
    if (gain_code > 0x50) return; // Invalid code
    uint8_t mode2 = ADS1262_ReadRegister(ADS1262_REG_MODE2);
    mode2 = (mode2 & 0x0F) | (gain_code & 0xF0);
    ADS1262_WriteRegister(ADS1262_REG_MODE2, mode2);
}

/**
 * @brief Read the device ID register (ping).
 * @return Device ID register value (DEV_ID and REV_ID).
 */
uint8_t ADS1262_ReadID(void) {
    return ADS1262_ReadRegister(ADS1262_REG_ID);
}

/**
 * @brief Send the START1 command to begin continuous conversions.
 */
void ADS1262_StartADC(void) {
    uint8_t cmd = ADS1262_CMD_START1;
    ADS1262_CS_Enable();
    BSP_SPI_Write(ADS1262_spi_id, &cmd, 1);
    ADS1262_CS_Disable();
}

/**
 * @brief Send the STOP1 command to stop conversions.
 */
void ADS1262_StopADC(void) {
    uint8_t cmd = ADS1262_CMD_STOP1;
    ADS1262_CS_Enable();
    BSP_SPI_Write(ADS1262_spi_id, &cmd, 1);
    ADS1262_CS_Disable();
}

/* Example usage:
#include "ads1262.h"
#include "bsp.h"

// Initialize BSP first
BSP_Init();

// Initialize ADS1262 with SPI ID 2 (assuming SPI2 is configured for ADS1262)
ADS1262_Init(BSP_SPI_ID_2, GPIOB, GPIO_PIN_13); // CS on PB13
ADS1262_StartADC();
BSP_Delay(10); // Wait for first conversion (if DRDY not used)
int32_t adcValue = ADS1262_ReadADC1();
*/
