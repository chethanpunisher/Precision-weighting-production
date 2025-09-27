/* app.c - Example application using ADS1262 with BSP layer, filters, and weight scale middleware */

#include "bsp.h"
#include "ads1262.h"
#include "filter.h"
#include "weight_scale.h"
#include "lcd.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "eeprom.h"

/* Force calibration at power-up even if EEPROM has constants (set to 1 to force) */
#ifndef FORCE_CAL_AT_BOOT
#define FORCE_CAL_AT_BOOT 0
#endif

// Calibration state and scheduling flags
static int adc_stabilization_count = 0;
static int adc_stabilization_done = 0;

static int calibration_mode = 0;           // legacy flag (unused in interactive)
static int current_cal_point = 0;          // (unused in interactive)
static int calibration_instance = 0;       // (unused in interactive)
static int calibration0_complete = 0;      // RAW instance calibrated
static int calibration1_complete = 0;      // FIR instance calibrated
static int calibration2_complete = 0;      // MA instance calibrated
static int post_cal_wait_ticks = 0;        // (unused in interactive)

// Filter instances and buffers
static FIR_Filter_t fir_filter;
static MovingAverage_Filter_t ma_filter;
static EMA_Filter_t ema_filter;

// Filter buffers
static int32_t fir_buffer[FIR_LENGTH];
static int32_t ma_buffer[MA_LENGTH];

// ADC configuration constants
#define ADC_REFERENCE_VOLTAGE 5.0f  // Reference voltage in volts
#define ADC_RESOLUTION 8388608.0f   // 2^23 for 24-bit ADC (ADS1262)

// LCD hold behavior
#define DISPLAY_HOLD_THRESHOLD_G 0.01f
#define DISPLAY_HOLD_SAMPLES 10     // ~1s at 100ms loop
// Dynamic hold thresholds (coarse/fine with hysteresis)
#define HOLD_COARSE_THRESHOLD_G 0.5f
#define HOLD_FINE_THRESHOLD_G   0.05f
#define HOLD_HYSTERESIS_EXIT_G  0.2f

// Forward declarations
static float ADC_To_Voltage(int32_t adc_value);
static void APP_ConfigureFilters(void);
static void APP_HandleADCStabilization(int32_t adc_value);
static void APP_HandleCalibration(int32_t adc_value);
static void APP_MaybeStartSecondCalibration(void);
static void APP_DisplayWeights(int32_t adc_value);
static void APP_HandleCommands(void);
static float APP_ReadFIR_Average(void);
static float APP_ReadMA_SettledAverage(void);
static void APP_SetCalibrationFromLine(const char *line);
static void APP_RunConsolidatedCalibration(void);
static void APP_PollPB3_Button(void);
static uint8_t APP_ReadPA3_Debounced(void);
static void APP_PollPB4_GravityButton(void);
static float APP_SnapToNearest10g(float value_g);
// Snap helper: if within ±0.1g of a 10g multiple (…, 0, 10, 20, …, 100, …),
// return that exact multiple; otherwise return the original value
static float APP_SnapToNearest10g(float value_g)
{
    float nearest10 = roundf(value_g / 10.0f) * 10.0f;
    float diff = value_g - nearest10;
    if (diff < 0.0f) diff = -diff;
    if (diff <= 0.1f) {
        return nearest10;
    }
    return value_g;
}

// Splash/LCD hold to allow MA filter to settle
static uint32_t g_ma_startup_deadline_ms = 0;
static uint8_t g_splash_cleared = 0;
static uint8_t g_post_splash_tare_done = 0;

// Display hold state: freeze MAw when stable within threshold
static uint8_t g_display_hold_active = 0;
static float g_display_hold_value = 0.0f;
static uint16_t g_display_hold_stable_count = 0;
static float g_prev_ma_for_stability = 0.0f;
static uint8_t g_prev_ma_initialized = 0;
// Fine/coarse threshold state for hold logic
static uint8_t g_hold_fine_active = 0;

// Gravity mode state
static uint8_t g_gravity_active = 0;      // 1 when in gravity mode
static uint8_t g_gravity_stage = 0;       // 0: capture X next, 1: capture Y next, 2: calculate
static float g_gravity_x = 0.0f;          // weight in air
static float g_gravity_y = 0.0f;          // weight in water
static float g_last_ma_weight = 0.0f;     // last MAw value for captures


// Helper to parse tag=value float from a line
static int APP_ParseTagFloat(const char *line, const char *tag, float *out)
{
    const char *p = strstr(line, tag);
    if (!p) return 0;
    p += strlen(tag);
    char *endp = NULL;
    double v = strtod(p, &endp);
    if (p == endp) return 0;
    *out = (float)v;
    return 1;
}

static void APP_SetCalibrationFromLine(const char *line)
{
    // line is already lowercased in caller
    WeightScale_FilterType_t ft;
    if (strstr(line, "set calib raw") == line) ft = 0;
    else if (strstr(line, "set calib fir") == line) ft = 1;
    else if (strstr(line, "set calib ma") == line) ft = 2;
    else { UART_Printf2("ERR: unknown calib target\r\n"); return; }

    WeightScale_Calibration_t cal; memset(&cal, 0, sizeof(cal));
    cal.is_calibrated = 1;

    int ok = 1;
    ok &= APP_ParseTagFloat(line, "x0=", &cal.x0);
    ok &= APP_ParseTagFloat(line, "x1=", &cal.x1);
    ok &= APP_ParseTagFloat(line, "x2=", &cal.x2);
    ok &= APP_ParseTagFloat(line, "a=", &cal.slope);
    ok &= APP_ParseTagFloat(line, "b=", &cal.offset);
    ok &= APP_ParseTagFloat(line, "c=", &cal.c_coeff);

    if (!ok) { UART_Printf2("ERR: missing fields (need x0,x1,x2,a,b,c)\r\n"); return; }

    WeightScale_SetCalibration(ft, &cal);
    if (WeightScale_IsCalibrated(ft)) {
        UART_Printf2("OK: calib set for %s\r\n", (ft==0?"RAW":(ft==1?"FIR":"MA")));
        if (ft==0) calibration0_complete=1; else if (ft==1) calibration1_complete=1; else calibration2_complete=1;
    } else {
        UART_Printf2("ERR: invalid calibration constants\r\n");
    }
}

// UART command handling
static void APP_RequestStartCalibration(void);
static void APP_PrintCalibrationConstants(void);

static void APP_OnUartByte(uint8_t b)
{
    static char cmd_buf[256];
    static uint8_t idx = 0;
    static uint8_t overflow = 0;

    if (b == '\r' || b == '\n') {
        if (overflow) {
            // Discard the whole overlong line
            overflow = 0;
            idx = 0;
            return;
        }
        cmd_buf[idx] = '\0';
        idx = 0;
        // normalize: trim spaces and lowercase
        char tmp[256];
        size_t len = strlen(cmd_buf);
        if (len >= sizeof(tmp)) len = sizeof(tmp)-1;
        for (size_t i=0;i<len;i++){ tmp[i] = (cmd_buf[i]>='A'&&cmd_buf[i]<='Z')?(char)(cmd_buf[i]-'A'+'a'):cmd_buf[i]; }
        tmp[len]='\0';
        // trim leading/trailing spaces
        char *p = tmp; while (*p==' '||*p=='\t') p++;
        size_t n = strlen(p); while (n>0 && (p[n-1]==' '||p[n-1]=='\t')) p[--n]='\0';
        if (p[0] == '\0') return;
        if (strcmp(p, "start calibration") == 0) {
            APP_RequestStartCalibration();
        } else if (strcmp(p, "get calibration") == 0) {
            APP_PrintCalibrationConstants();
        } else if (strstr(p, "set calib ") == p) {
            APP_SetCalibrationFromLine(p);
        } else {
            UART_Printf2("Unknown cmd: %s\r\n", p);
        }
        return;
    }

    if (!overflow) {
        if (idx < sizeof(cmd_buf) - 1) {
            cmd_buf[idx++] = (char)b;
        } else {
            // Enter overflow mode: keep discarding until newline
            overflow = 1;
        }
    }
}

// UART RX ring buffer (producer: ISR, consumer: main)
#define APP_UART_RX_BUF_SIZE 128
static volatile uint8_t app_uart_rx_buf[APP_UART_RX_BUF_SIZE];
static volatile uint16_t app_uart_rx_head = 0;
static volatile uint16_t app_uart_rx_tail = 0;

static void APP_UartRx_ISR_Byte(uint8_t b)
{
    uint16_t next = (uint16_t)((app_uart_rx_head + 1) % APP_UART_RX_BUF_SIZE);
    if (next == app_uart_rx_tail) {
        // overflow: drop oldest
        app_uart_rx_tail = (uint16_t)((app_uart_rx_tail + 1) % APP_UART_RX_BUF_SIZE);
    }
    app_uart_rx_buf[app_uart_rx_head] = b;
    app_uart_rx_head = next;
}

static void APP_ProcessUartRx(void)
{
    while (app_uart_rx_tail != app_uart_rx_head) {
        uint8_t b = app_uart_rx_buf[app_uart_rx_tail];
        app_uart_rx_tail = (uint16_t)((app_uart_rx_tail + 1) % APP_UART_RX_BUF_SIZE);
        APP_OnUartByte(b);
    }
}

static volatile int cal_interactive = 0;   // 1 when waiting for PB4 presses
static volatile int cal_stage = 0;         // 0:0g, 1:10g, 2:100g, 3:done
static volatile int pb4_step_request = 0;  // set by PB4 ISR
static volatile int pb3_tare_request = 0;  // set by PB3 ISR

static void APP_PrintCalibrationConstants(void)
{
    WeightScale_Calibration_t c0, c1, c2;
    WeightScale_GetCalibration(0, &c0);
    WeightScale_GetCalibration(1, &c1);
    WeightScale_GetCalibration(2, &c2);
    UART_Printf2("CAL RAW:  x0=%.2f x1=%.2f x2=%.2f A=%.9e B=%.9e C=%.3f\r\n", c0.x0, c0.x1, c0.x2, c0.slope, c0.offset, c0.c_coeff);
    UART_Printf2("CAL FIR:  x0=%.2f x1=%.2f x2=%.2f A=%.9e B=%.9e C=%.3f\r\n", c1.x0, c1.x1, c1.x2, c1.slope, c1.offset, c1.c_coeff);
    UART_Printf2("CAL MA:   x0=%.2f x1=%.2f x2=%.2f A=%.9e B=%.9e C=%.3f\r\n", c2.x0, c2.x1, c2.x2, c2.slope, c2.offset, c2.c_coeff);
}

static void APP_RequestStartCalibration(void)
{
    if (!adc_stabilization_done) {
        UART_Printf2("ERR: ADC not stabilized yet.\r\n");
        return;
    }
    calibration0_complete = 0;
    calibration1_complete = 0;
    calibration2_complete = 0;
    cal_interactive = 1;
    cal_stage = 0;
    UART_Printf2("CMD: starting calibration. Stage 1: 0g then press PB4.\r\n");
}

// Button handlers (registered to BSP EXTI)
static void APP_Button_PB3_Tare(void)
{
    // Defer tare to main context
    pb3_tare_request = 1;
}

static void APP_CaptureStage(int stage)
{
    if (stage == 0) {
        UART_Printf2("Capturing 0g...\r\n");
        lcdUpperRowWrite("Capturing 0g  ");
        lcdLowerRowWrite("Please wait    ");
        BSP_Delay(3000);
        int32_t raw = ADS1262_ReadADC1();
        WeightScale_SetCalibrationPoint_Silent(0, 0, (float)raw);
        FIR_Init(&fir_filter, (float*)fir_coefficients, fir_buffer, FIR_LENGTH);
        float fir0 = APP_ReadFIR_Average();
        WeightScale_SetCalibrationPoint_Silent(1, 0, fir0);
        MovingAverage_Init(&ma_filter, ma_buffer, MA_LENGTH);
        float ma0 = APP_ReadMA_SettledAverage();
        WeightScale_SetCalibrationPoint_Silent(2, 0, ma0);
        UART_Printf2("0g capture complete. Place 10g and press PB4.\r\n");
    } else if (stage == 1) {
        UART_Printf2("Capturing 10g... Settling 10s\r\n");
        lcdUpperRowWrite("Capturing 10g ");
        lcdLowerRowWrite("Please wait    ");
        BSP_Delay(10000);
        int32_t raw = ADS1262_ReadADC1();
        WeightScale_SetCalibrationPoint_Silent(0, 1, (float)raw);
        FIR_Init(&fir_filter, (float*)fir_coefficients, fir_buffer, FIR_LENGTH);
        float fir1 = APP_ReadFIR_Average();
        WeightScale_SetCalibrationPoint_Silent(1, 1, fir1);
        MovingAverage_Init(&ma_filter, ma_buffer, MA_LENGTH);
        float ma1 = APP_ReadMA_SettledAverage();
        WeightScale_SetCalibrationPoint_Silent(2, 1, ma1);
        UART_Printf2("10g capture complete. Place 100g and press PB4.\r\n");
    } else if (stage == 2) {
        UART_Printf2("Capturing 100g... Settling 12s\r\n");
        lcdUpperRowWrite("Capturing 100g");
        lcdLowerRowWrite("Please wait    ");
        BSP_Delay(12000);
        int32_t raw = ADS1262_ReadADC1();
        WeightScale_SetCalibrationPoint_Silent(0, 2, (float)raw);
        FIR_Init(&fir_filter, (float*)fir_coefficients, fir_buffer, FIR_LENGTH);
        float fir2 = APP_ReadFIR_Average();
        WeightScale_SetCalibrationPoint_Silent(1, 2, fir2);
        MovingAverage_Init(&ma_filter, ma_buffer, MA_LENGTH);
        float ma2 = APP_ReadMA_SettledAverage();
        WeightScale_SetCalibrationPoint_Silent(2, 2, ma2);
        WeightScale_CalculateCalibration(0);
        WeightScale_CalculateCalibration(1);
        WeightScale_CalculateCalibration(2);
        calibration0_complete = WeightScale_IsCalibrated(0);
        calibration1_complete = WeightScale_IsCalibrated(1);
        calibration2_complete = WeightScale_IsCalibrated(2);
        cal_interactive = 0;
        cal_stage = 3;
        UART_Printf2("All calibrations complete.\r\n");
        // Persist resulting calibration constants to EEPROM for all three instances
        WeightScale_Calibration_t c0, c1, c2;
        WeightScale_GetCalibration(0, &c0);
        WeightScale_GetCalibration(1, &c1);
        WeightScale_GetCalibration(2, &c2);
        // Layout: RAW[0..5], FIR[6..11], MA[12..17], each as [x0,x1,x2,slope,offset,c]
        float toSave18[18] = {
            c0.x0, c0.x1, c0.x2, c0.slope, c0.offset, c0.c_coeff,
            c1.x0, c1.x1, c1.x2, c1.slope, c1.offset, c1.c_coeff,
            c2.x0, c2.x1, c2.x2, c2.slope, c2.offset, c2.c_coeff
        };
        if (Calibration_SaveN(toSave18, 18) == HAL_OK) {
            UART_Printf2("Calibration (all instances) saved to EEPROM.\r\n");
        } else {
            UART_Printf2("ERR: Failed to save calibration (all instances) to EEPROM.\r\n");
        }
    }
}

static void APP_Button_PB4_CalStep(void)
{
    if (!cal_interactive) {
        // When not in calibration, PB4 is used for gravity-mode long-press.
        // Short press behavior for PB4 is unused here.
        return;
    }
    // During calibration, PB4 acts as the guiding/step button
    pb4_step_request = 1; // Defer stage capture to main context
}

// Consolidated staged calibration via buttons
static void APP_RunConsolidatedCalibration(void)
{
    UART_Printf2("=== CONSOLIDATED CALIBRATION (button-driven) START ===\r\n");
    UART_Printf2("Stage 1: Ensure NO LOAD (0g), then press PB3 to capture.\r\n");
    cal_interactive = 1;
    cal_stage = 0;
    // LCD guidance
    lcdUpperRowWrite("NO LOAD (0g)  ");
    lcdLowerRowWrite("Press PB3      ");
}

// PB3 polling-based button handling (active-low). Short press -> TARE; Long press (>=5s) -> start calibration
static void APP_PollPB3_Button(void)
{
    static uint8_t was_low = 0;
    static uint32_t press_start_ms = 0;
    static uint8_t long_action_done = 0;

    GPIO_PinState state = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3);
    uint32_t now = HAL_GetTick();

    if (state == GPIO_PIN_RESET) { // active low pressed
        if (!was_low) {
            was_low = 1;
            press_start_ms = now;
            long_action_done = 0;
        } else {
            if (!long_action_done && (now - press_start_ms) >= 5000u) {
                // Long press detected: enter calibration if not already
                if (!cal_interactive) {
                    APP_RunConsolidatedCalibration();
                }
                long_action_done = 1;
            }
        }
    } else { // released
        if (was_low) {
            // If currently in calibration, any toggle steps to next stage
            if (cal_interactive) {
                pb4_step_request = 1; // reuse step request
            } else {
                // Not in calibration: short press (no long action) -> tare
                if (!long_action_done) {
                    if (WeightScale_IsCalibrated(0)) WeightScale_Tare(0);
                    if (WeightScale_IsCalibrated(1)) WeightScale_Tare(1);
                    if (WeightScale_IsCalibrated(2)) WeightScale_Tare(2);
                    UART_Printf2("Tare executed (PB3 short press).\r\n");
                }
            }
            was_low = 0;
        }
    }
}

// PB4 polling-based long press to drive gravity mode stages
static void APP_PollPB4_GravityButton(void)
{
    static uint8_t was_low = 0;
    static uint32_t press_start_ms = 0;
    static uint8_t long_action_done = 0;

    GPIO_PinState state = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4);
    uint32_t now = HAL_GetTick();

    if (state == GPIO_PIN_RESET) { // active low pressed
        if (!was_low) {
            was_low = 1;
            press_start_ms = now;
            long_action_done = 0;
        } else {
            if (!long_action_done && (now - press_start_ms) >= 1000u) {
                long_action_done = 1;
                if (!g_gravity_active) {
                    // Enter gravity mode step 1
                    if (adc_stabilization_done && calibration0_complete && calibration1_complete && calibration2_complete && !cal_interactive) {
                        g_gravity_active = 1;
                        g_gravity_stage = 0;
                        lcdUpperRowWrite("Put sample inAir");
                        lcdLowerRowWrite("                ");
                        UART_Printf2("Gravity mode: Step 1 (Air).\r\n");
                    }
                } else {
                    // Advance stages or exit depending on state
                    if (g_gravity_stage == 0) {
                        g_gravity_x = g_last_ma_weight;
                        UART_Printf2("Gravity X captured: %.3fg\r\n", g_gravity_x);
                        g_gravity_stage = 1;
                        lcdUpperRowWrite("Dip sample water");
                        lcdLowerRowWrite("                ");
                    } else if (g_gravity_stage == 1) {
                        g_gravity_y = g_last_ma_weight;
                        UART_Printf2("Gravity Y captured: %.3fg\r\n", g_gravity_y);
                        g_gravity_stage = 2;
                        lcdUpperRowWrite("Hold to calc    ");
                        lcdLowerRowWrite("                ");
                    } else if (g_gravity_stage == 2) {
                        // Calculate specific gravity: x / (x - y)
                        float denom = (g_gravity_x - g_gravity_y);
                        float sg = 0.0f;
                        if (denom != 0.0f) {
                            sg = g_gravity_x / denom;
                        }
                        char line1[17];
                        char line2[17];
                        // Show result and prompt to exit on next long-press
                        snprintf(line1, sizeof(line1), "Specific gravity");
                        {
                            int n = snprintf(line2, sizeof(line2), "%13.4f", sg);
                            for (int i = n; i < 16; i++) line2[i] = ' ';
                            line2[16] = '\0';
                        }
                        lcdUpperRowWrite(line1);
                        lcdLowerRowWrite(line2);
                        UART_Printf2("Specific gravity: %.4f (X=%.3f, Y=%.3f)\r\n", sg, g_gravity_x, g_gravity_y);
                        // Next long press will exit
                        g_gravity_stage = 3;
                    } else {
                        // Exit gravity mode
                        g_gravity_active = 0;
                        g_gravity_stage = 0;
                        UART_Printf2("Gravity mode exited.\r\n");
                        // Clear upper row prompt; lower row will resume in APP_DisplayWeights
                        lcdUpperRowWrite("                ");
                    }
                }
            }
        }
    } else { // released
        if (was_low) {
            was_low = 0;
            // Short press behavior: if result shown (stage 3), exit gravity mode
            if (!long_action_done && g_gravity_active && g_gravity_stage == 3) {
                g_gravity_active = 0;
                g_gravity_stage = 0;
                UART_Printf2("Gravity mode exited (short press).\r\n");
                lcdUpperRowWrite("                ");
            }
        }
    }
}

// Debounce helper for PA3 (returns 1 on stable active-low press, else 0)
static uint8_t APP_ReadPA3_Debounced(void)
{
    // Simple debounce: require stable low for ~20ms
    const uint32_t debounce_ms = 20u;
    GPIO_PinState s1 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3);
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < debounce_ms) {
        GPIO_PinState s2 = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3);
        if (s2 != s1) {
            // Unstable
            return 0;
        }
    }
    return (s1 == GPIO_PIN_RESET) ? 1u : 0u; // active low
}

// Process deferred button actions in main context
static void APP_ProcessDeferredButtons(void)
{
    if (pb3_tare_request) {
        pb3_tare_request = 0;
        if (WeightScale_IsCalibrated(0)) WeightScale_Tare(0);
        if (WeightScale_IsCalibrated(1)) WeightScale_Tare(1);
        if (WeightScale_IsCalibrated(2)) WeightScale_Tare(2);
        UART_Printf2("Tare executed.\r\n");
    }
    if (pb4_step_request) {
        pb4_step_request = 0;
        if (cal_interactive && cal_stage <= 2) {
            APP_CaptureStage(cal_stage);
            cal_stage++;
            // Update LCD guidance for next stage
            if (cal_stage == 1) {
                lcdUpperRowWrite("Place 10g      ");
                lcdLowerRowWrite("Press PB3      ");
            } else if (cal_stage == 2) {
                lcdUpperRowWrite("Place 100g     ");
                lcdLowerRowWrite("Press PB3      ");
            } else if (cal_stage >= 3) {
                lcdUpperRowWrite("Cal Done       ");
                lcdLowerRowWrite("Measuring...   ");
            }
        }
    }
}

// Update stabilization to launch interactive flow
static void APP_HandleADCStabilization(int32_t adc_value)
{
    if (adc_stabilization_done) return;
    adc_stabilization_count++;
    if (adc_stabilization_count <= 5) {
        UART_Printf2("Stabilizing ADC... Reading %d/5 (Discarding: %ld)\r\n",
                      adc_stabilization_count, (long)adc_value);
    }
    if (adc_stabilization_count >= 5) {
        adc_stabilization_done = 1;
        UART_Printf2("ADC stabilized!\r\n");
        // If calibration was loaded from EEPROM, begin measuring; otherwise start guided calibration
        if (calibration0_complete && calibration1_complete && calibration2_complete) {
            UART_Printf2("Calibration present. Starting measurement.\r\n");
        } else {
            APP_RunConsolidatedCalibration();
        }
    }
}

// Function to convert ADC value to voltage
float ADC_To_Voltage(int32_t adc_value) {
    float voltage = (float)adc_value * (ADC_REFERENCE_VOLTAGE / ADC_RESOLUTION);
    return voltage;
}

// Function to configure filters based on application needs
void APP_ConfigureFilters(void) {
    EMA_SetAlpha(&ema_filter, 0.02f);
    UART_Printf2("Filters: FIR(5-tap) | MA(100-samples) | EMA(α=0.02)\r\n");
}

// Function to handle calibration process during initialization
void APP_HandleCalibration(int32_t adc_value) {
    if (!calibration_mode) return;

    float cal_adc = 0.0f;
    if (calibration_instance == 0) {
        cal_adc = (float)adc_value; // RAW
    } else if (calibration_instance == 1) {
        cal_adc = APP_ReadFIR_Average();
    } else {
        // MA instance: long settle + averaging
        cal_adc = APP_ReadMA_SettledAverage();
    }

    WeightScale_SetCalibrationPoint((WeightScale_FilterType_t)calibration_instance, current_cal_point, cal_adc);
    current_cal_point++;

    if (current_cal_point >= 3) {
        WeightScale_CalculateCalibration((WeightScale_FilterType_t)calibration_instance);

        if (calibration_instance == 0) {
            calibration0_complete = 1;
            // Immediately start FIR calibration
            UART_Printf2("RAW calibration complete. Starting FIR calibration...\r\n");
            FIR_Init(&fir_filter, (float*)fir_coefficients, fir_buffer, FIR_LENGTH);
            calibration_mode = 1;
            current_cal_point = 0;
            calibration_instance = 1;
            WeightScale_StartCalibration(1);
        } else if (calibration_instance == 1) {
            calibration1_complete = 1;
            // Immediately start MA calibration (with long settle inside)
            UART_Printf2("FIR calibration complete. Starting MA calibration...\r\n");
            MovingAverage_Init(&ma_filter, ma_buffer, MA_LENGTH);
            calibration_mode = 1;
            current_cal_point = 0;
            calibration_instance = 2;
            WeightScale_StartCalibration(2);
        } else {
            calibration2_complete = 1;
            calibration_mode = 0;
            UART_Printf2("All calibrations complete. Entering normal operation.\r\n");
        }
    }
}

// Function to start the next calibrations after delays (no-op)
void APP_MaybeStartSecondCalibration(void) { /* no-op */ }

// Display after all three are completed
void APP_DisplayWeights(int32_t adc_value) {
    // Do not show weights during calibration flow
    // if (cal_interactive) return;
    if (!(calibration0_complete && calibration1_complete && calibration2_complete)) return;

    WeightScale_UpdateWeight(0, adc_value); // RAW
    WeightScale_UpdateWeight(1, adc_value); // FIR
    WeightScale_UpdateWeight(2, adc_value); // MA

    int32_t fir_filtered = FIR_Update(&fir_filter, adc_value);
    int32_t ma_filtered  = MovingAverage_Update(&ma_filter, adc_value);
    int32_t ema_filtered = EMA_Update(&ema_filter, adc_value);

    float raw_weight = WeightScale_GetCurrentWeight(0);
    float fir_weight = WeightScale_GetCurrentWeight(1);
    float ma_weight  = WeightScale_GetCurrentWeight(2);
    g_last_ma_weight = ma_weight;

    UART_Printf2("ADC:%ld | Raw:%.3fg | FIRw:%.3fg | MAw:%.3fg | FIR:%ld | MA:%ld | EMA:%ld | ",
        (long)adc_value,
        raw_weight,
        fir_weight,
        ma_weight,
        fir_filtered, ma_filtered, ema_filtered);

    UART_Printf2((WeightScale_GetTareOffset(0) != 0.0f)?"TARED\r\n":"NOTARED\r\n");

    // During splash hold, keep LCD as-is
    uint32_t now = HAL_GetTick();
    if (now < g_ma_startup_deadline_ms) {
        return;
    }
    if (!g_splash_cleared) {
        clearLCD();
        g_splash_cleared = 1;
        // Perform a tare once right after splash period ends
        if (!g_post_splash_tare_done) {
            if (WeightScale_IsCalibrated(0)) WeightScale_Tare(0);
            if (WeightScale_IsCalibrated(1)) WeightScale_Tare(1);
            if (WeightScale_IsCalibrated(2)) WeightScale_Tare(2);
            g_post_splash_tare_done = 1;
        }
    }
    // If in gravity mode and result is shown (stage 3), skip lower row update here
    if (g_gravity_active && g_gravity_stage == 3) {
        return;
    }

    // Stability hold logic for MAw on LCD (dynamic thresholds)
    if (!g_prev_ma_initialized) {
        g_prev_ma_initialized = 1;
        g_prev_ma_for_stability = ma_weight;
        g_display_hold_stable_count = 0;
        g_display_hold_active = 0;
        g_display_hold_value = 0.0f;
    } else {
        // Determine current dynamic threshold
        float hold_threshold = g_hold_fine_active ? HOLD_FINE_THRESHOLD_G : HOLD_COARSE_THRESHOLD_G;

        // Evaluate deviation from the current baseline (held value if active, otherwise last stability reference)
        float baseline = g_display_hold_active ? g_display_hold_value : g_prev_ma_for_stability;
        float delta_from_baseline = ma_weight - baseline;
        if (delta_from_baseline < 0.0f) delta_from_baseline = -delta_from_baseline;

        // Enter fine mode when a large deviation occurs (>= 0.5g)
        if (!g_hold_fine_active && delta_from_baseline >= HOLD_COARSE_THRESHOLD_G) {
            g_hold_fine_active = 1;
        }

        if (g_display_hold_active) {
            // Release hold only when deviation from held value exceeds threshold
            float delta_hold = ma_weight - g_display_hold_value;
            if (delta_hold < 0.0f) delta_hold = -delta_hold;
            // If deviation exceeds hysteresis exit while settled, revert to coarse mode
            if (g_hold_fine_active && delta_hold > HOLD_HYSTERESIS_EXIT_G) {
                g_hold_fine_active = 0;
                hold_threshold = HOLD_COARSE_THRESHOLD_G;
            }
            if (delta_hold > hold_threshold) {
                g_display_hold_active = 0;
                g_display_hold_stable_count = 0;
            }
        }

        if (!g_display_hold_active) {
            // Build up stability counter based on consecutive small changes
            float delta_prev = ma_weight - g_prev_ma_for_stability;
            if (delta_prev < 0.0f) delta_prev = -delta_prev;
            if (delta_prev <= hold_threshold) {
                if (g_display_hold_stable_count < 0xFFFF) g_display_hold_stable_count++;
                if (g_display_hold_stable_count >= DISPLAY_HOLD_SAMPLES) {
                    g_display_hold_active = 1;
                    g_display_hold_value = (ma_weight < DISPLAY_HOLD_THRESHOLD_G) ? 0.0f : ma_weight;
                }
            } else {
                g_display_hold_stable_count = 0;
            }
        }

        g_prev_ma_for_stability = ma_weight;
    }

    float display_ma = g_display_hold_active
        ? g_display_hold_value
        : ma_weight;
    if (display_ma < DISPLAY_HOLD_THRESHOLD_G) {
        display_ma = 0.0f;
    }
    // Snap display to exact 10g multiples when within ±0.1g (e.g., 9.924→10.000, 99.95→100.000)
    display_ma = APP_SnapToNearest10g(display_ma);

    char line2[17];
    int n2 = snprintf(line2, sizeof(line2), "MAw:%7.3fg",  display_ma);
    for (int i = n2; i < 16; i++) line2[i] = ' ';
    line2[16] = '\0';
    if (!cal_interactive) {
        lcdLowerRowWrite(line2);
    }
}

// Function to handle user commands (only after calibration)
void APP_HandleCommands(void) {
    if (!calibration0_complete) return;
    // static int command_counter = 0;
    // // command_counter++;
    // if (command_counter == 500) {
    //     if (WeightScale_IsCalibrated(0)) {
    //         WeightScale_Tare(0);
    //     }
    // }
    // if (command_counter >= 1000) {
    //     command_counter = 0;
    // }
}

// Helper: warm up and average FIR-filtered ADC samples at DR=10SPS (~100ms/sample)
static float APP_ReadFIR_Average(void)
{
    const uint16_t warmup = (FIR_LENGTH * 3);
    for (uint16_t i = 0; i < warmup; i++) {
        int32_t raw = ADS1262_ReadADC1();
        (void)FIR_Update(&fir_filter, raw);
        BSP_Delay(110);
    }
    const uint16_t avgN = 16;
    int64_t acc = 0;
    for (uint16_t i = 0; i < avgN; i++) {
        int32_t raw = ADS1262_ReadADC1();
        int32_t fir = FIR_Update(&fir_filter, raw);
        acc += fir;
        BSP_Delay(110);
    }
    return (float)(acc / (int32_t)avgN);
}

// Helper: long settle and average MA-filtered ADC samples at DR=10SPS (~100ms/sample)
static float APP_ReadMA_SettledAverage(void)
{
    const uint16_t settleN = 130; // ~13s
    for (uint16_t i = 0; i < settleN; i++) {
        int32_t raw = ADS1262_ReadADC1();
        (void)MovingAverage_Update(&ma_filter, raw);
        BSP_Delay(110);
    }
    const uint16_t avgN = 20; // ~2s averaging
    int64_t acc = 0;
    for (uint16_t i = 0; i < avgN; i++) {
        int32_t raw = ADS1262_ReadADC1();
        int32_t ma = MovingAverage_Update(&ma_filter, raw);
        acc += ma;
        BSP_Delay(110);
    }
    return (float)(acc / (int32_t)avgN);
}

void APP_Init(void)
{
    if (BSP_Init() != BSP_OK) { while(1); }
    EEPROM_Init(&hi2c1);
    UART_Printf2("ADC_ID: %d\r\n", ADS1262_ReadID());

    HAL_GPIO_WritePin(ADS1262_PWDN_GPIO_Port, ADS1262_PWDN_Pin, GPIO_PIN_SET);
    ADS1262_Init(BSP_SPI_ID_2, GPIOB, GPIO_PIN_13);
    ADS1262_SetDataRate(ADS1262_DR_10SPS);
    ADS1262_SetGain(ADS1262_GAIN_32V);
    ADS1262_StartADC();

    FIR_Init(&fir_filter, (float*)fir_coefficients, fir_buffer, FIR_LENGTH);
    MovingAverage_Init(&ma_filter, ma_buffer, MA_LENGTH);
    EMA_Init(&ema_filter, 0.02f);
    APP_ConfigureFilters();

    // Initialize LCD
    initLCD();
    clearLCD();
    // Show splash for 10s to allow MA to settle
    g_ma_startup_deadline_ms = (uint32_t)(HAL_GetTick() + 10000u);
    lcdUpperRowWrite("PIE INDIA       ");
    lcdLowerRowWrite("                ");

    WeightScale_Init();
    WeightScale_InitInstance(0, NULL, NULL, NULL);              // RAW
    WeightScale_InitInstance(1, &fir_filter, NULL, NULL);       // FIR
    WeightScale_InitInstance(2, NULL, &ma_filter, NULL);        // MA

    // Register EXTI callbacks for buttons
    BSP_EXTI_Register_PB3_Callback(APP_Button_PB3_Tare);
    // BSP_EXTI_Register_PA7_Callback(APP_Button_PA7_CalStep);
    BSP_EXTI_Register_PB4_Callback(APP_Button_PB4_CalStep);

    // Register UART RX callback: enqueue into ring (parsed in main)
    BSP_UART2_Register_RxCallback(APP_UartRx_ISR_Byte);

    UART_Printf2("=== ADS1262 + Filters + Weight Scale Ready ===\r\n");
    UART_Printf2("Data Rate: 10 SPS, Gain: 32V\r\n");
    UART_Printf2("Calibration: Use PA7 to step 0g -> 10g -> 100g. PA6 = TARE.\r\n");
    UART_Printf2("Starting ADC stabilization process...\r\n");
    UART_Printf2("================================================================\r\n");

    adc_stabilization_count = 0;
    adc_stabilization_done = 0;
    calibration0_complete = 0;
    calibration1_complete = 0;
    calibration2_complete = 0;
    cal_interactive = 0;
    cal_stage = 0;

    // Check force-calibration override first; else check presence flag and load
    if (FORCE_CAL_AT_BOOT) {
        UART_Printf2("FORCE_CAL_AT_BOOT=1: guided calibration will start after stabilization.\r\n");
    } else if (EEPROM_CalibrationPresent()) {
        float calN[18];
        uint8_t outN = 0;
        uint8_t cal_valid = 0;
        if (Calibration_LoadN(calN, 18, &outN, &cal_valid) == HAL_OK && cal_valid) {
            UART_Printf2("Calibration present in EEPROM. Using stored constants.\r\n");
            if (outN >= 18) {
                // Three instances: RAW(0), FIR(1), MA(2); each 6 floats [x0,x1,x2,slope,offset,c]
                WeightScale_Calibration_t c0, c1, c2;
                memset(&c0, 0, sizeof(c0)); memset(&c1, 0, sizeof(c1)); memset(&c2, 0, sizeof(c2));
                c0.is_calibrated = c1.is_calibrated = c2.is_calibrated = 1;
                // RAW
                c0.x0=calN[0]; c0.x1=calN[1]; c0.x2=calN[2]; c0.slope=calN[3]; c0.offset=calN[4]; c0.c_coeff=calN[5];
                // FIR
                c1.x0=calN[6]; c1.x1=calN[7]; c1.x2=calN[8]; c1.slope=calN[9]; c1.offset=calN[10]; c1.c_coeff=calN[11];
                // MA
                c2.x0=calN[12]; c2.x1=calN[13]; c2.x2=calN[14]; c2.slope=calN[15]; c2.offset=calN[16]; c2.c_coeff=calN[17];
                WeightScale_SetCalibration(0, &c0);
                WeightScale_SetCalibration(1, &c1);
                WeightScale_SetCalibration(2, &c2);
            } else if (outN >= 6) {
                // Backward-compatible: apply first 6 to all instances
                WeightScale_Calibration_t c;
                memset(&c, 0, sizeof(c)); c.is_calibrated = 1;
                c.x0=calN[0]; c.x1=calN[1]; c.x2=calN[2]; c.slope=calN[3]; c.offset=calN[4]; c.c_coeff=calN[5];
                WeightScale_SetCalibration(0, &c);
                WeightScale_SetCalibration(1, &c);
                WeightScale_SetCalibration(2, &c);
            }
            calibration0_complete = calibration1_complete = calibration2_complete = 1;
        } else {
            UART_Printf2("EEPROM flag set but load failed; guided calibration will start after stabilization.\r\n");
        }
    } else {
        UART_Printf2("No calibration in EEPROM. Guided calibration will start after stabilization.\r\n");
    }
}

void APP_ReadADC(void)
{
    (void)ADS1262_ReadID(); // ensure device communication
    int32_t adc_value = ADS1262_ReadADC1();

    // Process any UART bytes received (from ISR ring)
    APP_ProcessUartRx();

    if (!adc_stabilization_done) {
        APP_HandleADCStabilization(adc_value);
        return;
    }

    // Handle deferred button actions (tare/cal step)
    APP_ProcessDeferredButtons();

    // Poll PB3 as GPIO: short press = tare; long press (>=5s) = start calibration
    APP_PollPB3_Button();
    // Poll PB4 for gravity mode long-press state machine
    APP_PollPB4_GravityButton();

    APP_MaybeStartSecondCalibration();

    if (calibration0_complete && calibration1_complete && calibration2_complete) {
        APP_DisplayWeights(adc_value);
    }
}

int main(void)
{
    APP_Init();
    while(1) {
        APP_ReadADC();
        APP_HandleCommands();
        BSP_Delay(100);
    }
    return 0;
}
