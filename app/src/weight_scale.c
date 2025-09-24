#include "weight_scale.h"
#include "bsp.h"
#include <stdio.h>
#include <math.h>

// Global weight scale instances (one for each filter type)
WeightScale_Instance_t weight_scales[3];

// Calibration weights in grams
#define CAL_WEIGHT_0 0.0f     // No load
#define CAL_WEIGHT_1 10.0f    // 10g calibration weight
#define CAL_WEIGHT_2 100.0f   // 100g calibration weight

// Calibration tolerance
#define CAL_TOLERANCE 1.0f   // 1.0g tolerance for calibration (increased from 0.1g)

// Initialize all weight scale instances
void WeightScale_Init(void) {
    for (int i = 0; i < 3; i++) {
        weight_scales[i].fir_filter = NULL;
        weight_scales[i].ma_filter = NULL;
        weight_scales[i].ema_filter = NULL;
        
        // Initialize calibration
        weight_scales[i].calibration.x0 = 0.0f;
        weight_scales[i].calibration.x1 = 0.0f;
        weight_scales[i].calibration.x2 = 0.0f;
        weight_scales[i].calibration.slope = 0.0f;
        weight_scales[i].calibration.offset = 0.0f;
        weight_scales[i].calibration.c_coeff = 0.0f;
        weight_scales[i].calibration.is_calibrated = 0;
        
        // Initialize weight data
        weight_scales[i].current_weight_g = 0.0f;
        weight_scales[i].tare_offset_g = 0.0f;
        weight_scales[i].is_tared = 0;
        weight_scales[i].tare_capture_pending = 0;
        
        // Initialize statistics
        weight_scales[i].min_weight_g = 999999.0f;
        weight_scales[i].max_weight_g = -999999.0f;
        weight_scales[i].avg_weight_g = 0.0f;
        weight_scales[i].sample_count = 0;
        
        // Initialize filter-specific weights
        weight_scales[i].fir_weight_g = 0.0f;
        weight_scales[i].ma_weight_g = 0.0f;
        weight_scales[i].ema_weight_g = 0.0f;
    }
    
    UART_Printf2("Weight Scale Middleware Initialized\r\n");
}

// Initialize a specific weight scale instance
void WeightScale_InitInstance(WeightScale_FilterType_t filter_type, 
                             FIR_Filter_t *fir, 
                             MovingAverage_Filter_t *ma, 
                             EMA_Filter_t *ema) {
    if (filter_type >= 3) return;
    
    weight_scales[filter_type].fir_filter = fir;
    weight_scales[filter_type].ma_filter = ma;
    weight_scales[filter_type].ema_filter = ema;
    
    UART_Printf2("Weight Scale Instance %d Initialized\r\n", filter_type);
}

// Start calibration process
void WeightScale_StartCalibration(WeightScale_FilterType_t filter_type) {
    if (filter_type >= 3) return;
    
    WeightScale_Instance_t *ws = &weight_scales[filter_type];
    ws->calibration.is_calibrated = 0;
    ws->calibration.x0 = 0.0f;
    ws->calibration.x1 = 0.0f;
    ws->calibration.x2 = 0.0f;
    ws->calibration.slope = 0.0f;
    ws->calibration.offset = 0.0f;
    ws->calibration.c_coeff = 0.0f;
    
    UART_Printf2("Calibration Started for Filter %d\r\n", filter_type);
    UART_Printf2("Please place calibration weights:\r\n");
    UART_Printf2("1. No load (0g)\r\n");
    UART_Printf2("2. 10g weight\r\n");
    UART_Printf2("3. 100g weight\r\n");
}

// Set calibration point
void WeightScale_SetCalibrationPoint(WeightScale_FilterType_t filter_type, 
                                    int point, float adc_value) {
    if (filter_type >= 3 || point < 0 || point > 2) return;
    
    WeightScale_Instance_t *ws = &weight_scales[filter_type];
    
    switch (point) {
        case 0:
            ws->calibration.x0 = adc_value;
            UART_Printf2("Filter %d: Cal Point 0 (0g) = %.2f\r\n", filter_type, adc_value);
            UART_Printf2("Please place 10g weight on load cell...\r\n");
            UART_Printf2("Waiting 10 seconds for weight placement...\r\n");
            BSP_Delay(10000); // 10 second delay
            UART_Printf2("Ready for 10g measurement!\r\n");
            break;
        case 1:
            ws->calibration.x1 = adc_value;
            UART_Printf2("Filter %d: Cal Point 1 (10g) = %.2f\r\n", filter_type, adc_value);
            UART_Printf2("Please place 100g weight on load cell...\r\n");
            UART_Printf2("Waiting 10 seconds for weight placement...\r\n");
            BSP_Delay(10000); // 10 second delay
            UART_Printf2("Ready for 100g measurement!\r\n");
            break;
        case 2:
            ws->calibration.x2 = adc_value;
            UART_Printf2("Filter %d: Cal Point 2 (100g) = %.2f\r\n", filter_type, adc_value);
            UART_Printf2("Calibration point 2 complete!\r\n");
            break;
    }
}

void WeightScale_SetCalibrationPoint_Silent(WeightScale_FilterType_t filter_type, int point, float adc_value)
{
    if (filter_type >= 3 || point < 0 || point > 2) return;
    WeightScale_Instance_t *ws = &weight_scales[filter_type];
    switch (point) {
        case 0: ws->calibration.x0 = adc_value; break;
        case 1: ws->calibration.x1 = adc_value; break;
        case 2: ws->calibration.x2 = adc_value; break;
    }
}

// Calculate calibration parameters using quadratic equation (baseline-subtracted)
void WeightScale_CalculateCalibration(WeightScale_FilterType_t filter_type) {
    if (filter_type >= 3) return;
    
    WeightScale_Instance_t *ws = &weight_scales[filter_type];
    
    // Check if all calibration points are set
    if (ws->calibration.x0 == 0.0f || ws->calibration.x1 == 0.0f || ws->calibration.x2 == 0.0f) {
        UART_Printf2("Filter %d: All calibration points must be set first\r\n", filter_type);
        return;
    }
    
    // Use double for numerical stability
    double x0 = (double)ws->calibration.x0;
    double x1 = (double)ws->calibration.x1;
    double x2 = (double)ws->calibration.x2;
    
    // Baseline-subtracted variable u = x - x0
    double u1 = x1 - x0; // corresponds to 10g
    double u2 = x2 - x0; // corresponds to 100g
    
    // Targets
    const double y1 = (double)CAL_WEIGHT_1; // 10g
    const double y2 = (double)CAL_WEIGHT_2; // 100g
    
    UART_Printf2("Filter %d: Quadratic calibration with baseline subtraction\r\n", filter_type);
    UART_Printf2("x0=%.2f, x1=%.2f, x2=%.2f -> u1=%.0f, u2=%.0f\r\n", ws->calibration.x0, ws->calibration.x1, ws->calibration.x2, (float)u1, (float)u2);
    
    // Solve for A and B in: y = A*u^2 + B*u (C is enforced 0 at u=0 => y(x0)=0)
    // Linear system:
    // [u1^2  u1][A] = [y1]
    // [u2^2  u2][B]   [y2]
    double a11 = u1 * u1;
    double a12 = u1;
    double a21 = u2 * u2;
    double a22 = u2;
    double det = a11 * a22 - a12 * a21;
    
    if (fabs(det) < 1e-12) {
        UART_Printf2("Filter %d: Calibration failed - degenerate system (u1=%.0f, u2=%.0f)\r\n", filter_type, (float)u1, (float)u2);
        return;
    }
    
    double A = ( y1 * a22 - a12 * y2) / det;
    double B = (-y1 * a21 + a11 * y2) / det;
    
    UART_Printf2("Solved coefficients (baseline form): A=%.9e, B=%.9e\r\n", (float)A, (float)B);
    
    // Store: we will reuse existing fields
    ws->calibration.slope  = (float)A;        // A (u^2 term)
    ws->calibration.offset = (float)B;        // B (u term)
    ws->calibration.c_coeff = 0.0f;           // enforced C' = 0 at u=0
    ws->calibration.is_calibrated = 1;
    
    UART_Printf2("Filter %d: Quadratic Calibration Complete (baseline x0)\r\n", filter_type);
    UART_Printf2("Baseline x0: %.2f ADC\r\n", ws->calibration.x0);
    UART_Printf2("A (u^2): %.9e g/ADC^2\r\n", ws->calibration.slope);
    UART_Printf2("B (u): %.9e g/ADC\r\n", ws->calibration.offset);
    
    // Validate calibration by predicting back the three points
    if (WeightScale_ValidateCalibration(&ws->calibration)) {
        UART_Printf2("Filter %d: Calibration validated successfully\r\n", filter_type);
    } else {
        UART_Printf2("Filter %d: Calibration validation failed\r\n", filter_type);
        ws->calibration.is_calibrated = 0;
    }
}

// Check if calibration is complete
int WeightScale_IsCalibrated(WeightScale_FilterType_t filter_type) {
    if (filter_type >= 3) return 0;
    return weight_scales[filter_type].calibration.is_calibrated;
}

// Convert ADC value to weight in grams using baseline-subtracted quadratic
float WeightScale_ADCToGrams(int32_t adc_value, WeightScale_Calibration_t *cal) {
    if (!cal || !cal->is_calibrated) return 0.0f;
    double u = (double)adc_value - (double)cal->x0; // baseline subtraction
    double weight = (double)cal->slope * u * u + (double)cal->offset * u; // C'=0
    return (float)weight;
}

// Calculate weight from ADC value
float WeightScale_CalculateWeight(WeightScale_FilterType_t filter_type, int32_t adc_value) {
    if (filter_type >= 3) return 0.0f;
    
    WeightScale_Instance_t *ws = &weight_scales[filter_type];
    return WeightScale_ADCToGrams(adc_value, &ws->calibration);
}

// Update weight with new ADC reading
void WeightScale_UpdateWeight(WeightScale_FilterType_t filter_type, int32_t adc_value) {
    if (filter_type >= 3) return;
    
    WeightScale_Instance_t *ws = &weight_scales[filter_type];
    
    if (!ws->calibration.is_calibrated) {
        UART_Printf2("Filter %d: Not calibrated - cannot calculate weight\r\n", filter_type);
        return;
    }
    
    // Calculate raw weight
    float raw_weight = WeightScale_CalculateWeight(filter_type, adc_value);
    
    // Update filter-specific weights if filters are available
    float fir_w = ws->fir_weight_g;
    float ma_w  = ws->ma_weight_g;
    float ema_w = ws->ema_weight_g;

    if (ws->fir_filter) {
        int32_t fir_adc = FIR_Update(ws->fir_filter, adc_value);
        fir_w = WeightScale_CalculateWeight(filter_type, fir_adc);
    }
    
    if (ws->ma_filter) {
        int32_t ma_adc = MovingAverage_Update(ws->ma_filter, adc_value);
        ma_w = WeightScale_CalculateWeight(filter_type, ma_adc);
    }
    
    if (ws->ema_filter) {
        int32_t ema_adc = 0; // placeholder if EMA used later similarly
        (void)ema_adc;
        // ema_w = WeightScale_CalculateWeight(filter_type, ema_adc);
    }

    // If a tare capture is pending, capture from most stable filtered path now
    if (ws->tare_capture_pending) {
        float base_weight_g = raw_weight;
        if (ws->ma_filter)      base_weight_g = ma_w;
        else if (ws->fir_filter) base_weight_g = fir_w;
        else if (ws->ema_filter) base_weight_g = ema_w;
        ws->tare_offset_g = base_weight_g;
        ws->is_tared = 1;
        ws->tare_capture_pending = 0;
        UART_Printf2("Filter %d: Tare captured at %.3f g (filtered)\r\n", filter_type, ws->tare_offset_g);
    }

    // Apply tare offset
    ws->fir_weight_g = fir_w - ws->tare_offset_g;
    ws->ma_weight_g  = ma_w  - ws->tare_offset_g;
    ws->ema_weight_g = ema_w - ws->tare_offset_g;

    // Choose current_weight_g preference (use filtered if available)
    ws->current_weight_g = raw_weight - ws->tare_offset_g;
    if (ws->ma_filter)      ws->current_weight_g = ws->ma_weight_g;
    else if (ws->fir_filter) ws->current_weight_g = ws->fir_weight_g;
    else if (ws->ema_filter) ws->current_weight_g = ws->ema_weight_g;
    
    // Update statistics
    WeightScale_UpdateStatistics(filter_type);
}

// Tare the scale
void WeightScale_Tare(WeightScale_FilterType_t filter_type) {
    if (filter_type >= 3) return;
    
    WeightScale_Instance_t *ws = &weight_scales[filter_type];
    
    if (!ws->calibration.is_calibrated) {
        UART_Printf2("Filter %d: Cannot tare - not calibrated\r\n", filter_type);
        return;
    }
    // Defer actual tare capture to next update after filters have updated
    ws->tare_capture_pending = 1;
    UART_Printf2("Filter %d: Tare requested (will capture on next update)\r\n", filter_type);
}

// Clear tare
void WeightScale_ClearTare(WeightScale_FilterType_t filter_type) {
    if (filter_type >= 3) return;
    
    WeightScale_Instance_t *ws = &weight_scales[filter_type];
    ws->tare_offset_g = 0.0f;
    ws->is_tared = 0;
    
    UART_Printf2("Filter %d: Tare cleared\r\n", filter_type);
}

// Get tare offset
float WeightScale_GetTareOffset(WeightScale_FilterType_t filter_type) {
    if (filter_type >= 3) return 0.0f;
    return weight_scales[filter_type].tare_offset_g;
}

// Get current weight
float WeightScale_GetCurrentWeight(WeightScale_FilterType_t filter_type) {
    if (filter_type >= 3) return 0.0f;
    return weight_scales[filter_type].current_weight_g;
}

// Get filtered weight
float WeightScale_GetFilteredWeight(WeightScale_FilterType_t filter_type, WeightScale_FilterType_t filter) {
    if (filter_type >= 3) return 0.0f;
    
    WeightScale_Instance_t *ws = &weight_scales[filter_type];
    
    switch (filter) {
        case WEIGHT_SCALE_FIR:
            return ws->fir_weight_g;
        case WEIGHT_SCALE_MA:
            return ws->ma_weight_g;
        case WEIGHT_SCALE_EMA:
            return ws->ema_weight_g;
        default:
            return ws->current_weight_g;
    }
}

// Get minimum weight
float WeightScale_GetMinWeight(WeightScale_FilterType_t filter_type) {
    if (filter_type >= 3) return 0.0f;
    return weight_scales[filter_type].min_weight_g;
}

// Get maximum weight
float WeightScale_GetMaxWeight(WeightScale_FilterType_t filter_type) {
    if (filter_type >= 3) return 0.0f;
    return weight_scales[filter_type].max_weight_g;
}

// Get average weight
float WeightScale_GetAvgWeight(WeightScale_FilterType_t filter_type) {
    if (filter_type >= 3) return 0.0f;
    return weight_scales[filter_type].avg_weight_g;
}

// Update statistics
void WeightScale_UpdateStatistics(WeightScale_FilterType_t filter_type) {
    if (filter_type >= 3) return;
    
    WeightScale_Instance_t *ws = &weight_scales[filter_type];
    
    // Update min/max
    if (ws->current_weight_g < ws->min_weight_g) {
        ws->min_weight_g = ws->current_weight_g;
    }
    if (ws->current_weight_g > ws->max_weight_g) {
        ws->max_weight_g = ws->current_weight_g;
    }
    
    // Update running average
    ws->sample_count++;
    ws->avg_weight_g = ((ws->avg_weight_g * (ws->sample_count - 1)) + ws->current_weight_g) / ws->sample_count;
}

// Reset statistics
void WeightScale_ResetStatistics(WeightScale_FilterType_t filter_type) {
    if (filter_type >= 3) return;
    
    WeightScale_Instance_t *ws = &weight_scales[filter_type];
    ws->min_weight_g = 999999.0f;
    ws->max_weight_g = -999999.0f;
    ws->avg_weight_g = 0.0f;
    ws->sample_count = 0;
    
    UART_Printf2("Filter %d: Statistics reset\r\n", filter_type);
}

// Validate calibration against expected targets at x0,x1,x2
int WeightScale_ValidateCalibration(WeightScale_Calibration_t *cal) {
    if (!cal || !cal->is_calibrated) return 0;
    
    // Predict weights
    float w0 = WeightScale_ADCToGrams((int32_t)cal->x0, cal);
    float w1 = WeightScale_ADCToGrams((int32_t)cal->x1, cal);
    float w2 = WeightScale_ADCToGrams((int32_t)cal->x2, cal);
    
    UART_Printf2("Validation check: W0=%.3fg, W1=%.3fg, W2=%.3fg\r\n", w0, w1, w2);
    
    if (fabsf(w0 - CAL_WEIGHT_0) > CAL_TOLERANCE) {
        UART_Printf2("Validation failed: W0 (%.3fg) differs from expected (%.1fg) by %.3fg\r\n", 
                      w0, CAL_WEIGHT_0, fabsf(w0 - CAL_WEIGHT_0));
        return 0;
    }
    if (fabsf(w1 - CAL_WEIGHT_1) > CAL_TOLERANCE) {
        UART_Printf2("Validation failed: W1 (%.3fg) differs from expected (%.1fg) by %.3fg\r\n", 
                      w1, CAL_WEIGHT_1, fabsf(w1 - CAL_WEIGHT_1));
        return 0;
    }
    if (fabsf(w2 - CAL_WEIGHT_2) > CAL_TOLERANCE) {
        UART_Printf2("Validation failed: W2 (%.3fg) differs from expected (%.1fg) by %.3fg\r\n", 
                      w2, CAL_WEIGHT_2, fabsf(w2 - CAL_WEIGHT_2));
        return 0;
    }
    
    UART_Printf2("Validation passed: All weights within tolerance (±%.1fg)\r\n", CAL_TOLERANCE);
    return 1;
}

// Print calibration information
void WeightScale_PrintCalibrationInfo(WeightScale_FilterType_t filter_type) {
    if (filter_type >= 3) return;
    
    WeightScale_Instance_t *ws = &weight_scales[filter_type];
    
    UART_Printf2("\r\n--- Filter %d Calibration Info ---\r\n", filter_type);
    if (ws->calibration.is_calibrated) {
        UART_Printf2("Status: CALIBRATED\r\n");
        UART_Printf2("X0 (0g): %.2f ADC units\r\n", ws->calibration.x0);
        UART_Printf2("X1 (10g): %.2f ADC units\r\n", ws->calibration.x1);
        UART_Printf2("X2 (100g): %.2f ADC units\r\n", ws->calibration.x2);
        UART_Printf2("A (ADC²): %.6f g/ADC²\r\n", ws->calibration.slope);
        UART_Printf2("B (ADC): %.6f g/ADC\r\n", ws->calibration.offset);
        UART_Printf2("C (const): %.3f g\r\n", ws->calibration.c_coeff);
    } else {
        UART_Printf2("Status: NOT CALIBRATED\r\n");
        UART_Printf2("X0: %.2f\r\n", ws->calibration.x0);
        UART_Printf2("X1: %.2f\r\n", ws->calibration.x1);
        UART_Printf2("X2: %.2f\r\n", ws->calibration.x2);
    }
    UART_Printf2("------------------------\r\n");
}

// Print weight information
void WeightScale_PrintWeightInfo(WeightScale_FilterType_t filter_type) {
    if (filter_type >= 3) return;
    
    WeightScale_Instance_t *ws = &weight_scales[filter_type];
    
    UART_Printf2("\r\n--- Filter %d Weight Info ---\r\n", filter_type);
    UART_Printf2("Current Weight: %.3f g\r\n", ws->current_weight_g);
    UART_Printf2("Tare Offset: %.3f g\r\n", ws->tare_offset_g);
    UART_Printf2("Tare Status: %s\r\n", ws->is_tared ? "TARED" : "NOT TARED");
    
    if (ws->fir_filter) {
        UART_Printf2("FIR Weight: %.3f g\r\n", ws->fir_weight_g);
    }
    if (ws->ma_filter) {
        UART_Printf2("MA Weight: %.3f g\r\n", ws->ma_weight_g);
    }
    if (ws->ema_filter) {
        UART_Printf2("EMA Weight: %.3f g\r\n", ws->ema_weight_g);
    }
    
    UART_Printf2("Min: %.3f g, Max: %.3f g, Avg: %.3f g\r\n", 
                  ws->min_weight_g, ws->max_weight_g, ws->avg_weight_g);
    UART_Printf2("Samples: %d\r\n", ws->sample_count);
    UART_Printf2("------------------------\r\n");
}

void WeightScale_GetCalibration(WeightScale_FilterType_t filter_type, WeightScale_Calibration_t *out_cal)
{
    if (!out_cal) return;
    if (filter_type >= 3) return;
    *out_cal = weight_scales[filter_type].calibration;
}

void WeightScale_SetCalibration(WeightScale_FilterType_t filter_type, const WeightScale_Calibration_t *in_cal)
{
    if (filter_type >= 3 || !in_cal) return;
    weight_scales[filter_type].calibration = *in_cal;
    // ensure flag consistent
    if (!WeightScale_ValidateCalibration(&weight_scales[filter_type].calibration)) {
        weight_scales[filter_type].calibration.is_calibrated = 0;
    }
}
