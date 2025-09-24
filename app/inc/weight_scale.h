#ifndef WEIGHT_SCALE_H
#define WEIGHT_SCALE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "filter.h"

// Weight scale calibration structure
typedef struct {
    float x0;          // No load ADC value
    float x1;          // 5g load ADC value
    float x2;          // 50g load ADC value
    float slope;       // A coefficient (g/ADC²) for quadratic equation
    float offset;      // B coefficient (g/ADC) for quadratic equation
    float c_coeff;     // C coefficient (g) constant term for quadratic equation
    int is_calibrated; // Calibration status flag
} WeightScale_Calibration_t;

// Weight scale instance structure
typedef struct {
    // Filter information
    FIR_Filter_t *fir_filter;
    MovingAverage_Filter_t *ma_filter;
    EMA_Filter_t *ema_filter;
    
    // Calibration data
    WeightScale_Calibration_t calibration;
    
    // Current measurements
    float current_weight_g;      // Current weight in grams
    float tare_offset_g;         // Tare offset in grams
    int is_tared;                // Tare status flag
    int tare_capture_pending;    // If set, capture filtered tare at next update
    
    // Statistics
    float min_weight_g;          // Minimum weight recorded
    float max_weight_g;          // Maximum weight recorded
    float avg_weight_g;          // Running average weight
    int sample_count;            // Number of samples taken
    
    // Filter-specific weights
    float fir_weight_g;          // Weight from FIR filter
    float ma_weight_g;           // Weight from Moving Average filter
    float ema_weight_g;          // Weight from EMA filter
} WeightScale_Instance_t;

// Weight scale instance array (one for each filter type)
extern WeightScale_Instance_t weight_scales[3];

// Filter type enumeration
typedef enum {
    WEIGHT_SCALE_FIR = 0,        // FIR filter instance
    WEIGHT_SCALE_MA = 1,         // Moving Average filter instance
    WEIGHT_SCALE_EMA = 2         // EMA filter instance
} WeightScale_FilterType_t;

// Function prototypes

// Initialization
void WeightScale_Init(void);
void WeightScale_InitInstance(WeightScale_FilterType_t filter_type, 
                             FIR_Filter_t *fir, 
                             MovingAverage_Filter_t *ma, 
                             EMA_Filter_t *ema);

// Calibration functions
void WeightScale_StartCalibration(WeightScale_FilterType_t filter_type);
void WeightScale_SetCalibrationPoint(WeightScale_FilterType_t filter_type, 
                                    int point, float adc_value);
void WeightScale_SetCalibrationPoint_Silent(WeightScale_FilterType_t filter_type,
                                    int point, float adc_value);
void WeightScale_CalculateCalibration(WeightScale_FilterType_t filter_type);
int WeightScale_IsCalibrated(WeightScale_FilterType_t filter_type);

// Weight calculation
float WeightScale_CalculateWeight(WeightScale_FilterType_t filter_type, int32_t adc_value);
void WeightScale_UpdateWeight(WeightScale_FilterType_t filter_type, int32_t adc_value);

// Tare functions
void WeightScale_Tare(WeightScale_FilterType_t filter_type);
void WeightScale_ClearTare(WeightScale_FilterType_t filter_type);
float WeightScale_GetTareOffset(WeightScale_FilterType_t filter_type);

// Weight retrieval
float WeightScale_GetCurrentWeight(WeightScale_FilterType_t filter_type);
float WeightScale_GetFilteredWeight(WeightScale_FilterType_t filter_type, WeightScale_FilterType_t filter);
float WeightScale_GetMinWeight(WeightScale_FilterType_t filter_type);
float WeightScale_GetMaxWeight(WeightScale_FilterType_t filter_type);
float WeightScale_GetAvgWeight(WeightScale_FilterType_t filter_type);

// Statistics and analysis
void WeightScale_UpdateStatistics(WeightScale_FilterType_t filter_type);
void WeightScale_ResetStatistics(WeightScale_FilterType_t filter_type);
void WeightScale_PrintCalibrationInfo(WeightScale_FilterType_t filter_type);
void WeightScale_PrintWeightInfo(WeightScale_FilterType_t filter_type);

// Utility functions
float WeightScale_ADCToGrams(int32_t adc_value, WeightScale_Calibration_t *cal);
int WeightScale_ValidateCalibration(WeightScale_Calibration_t *cal);
void WeightScale_GetCalibration(WeightScale_FilterType_t filter_type, WeightScale_Calibration_t *out_cal);
void WeightScale_SetCalibration(WeightScale_FilterType_t filter_type, const WeightScale_Calibration_t *in_cal);

#ifdef __cplusplus
}
#endif

#endif // WEIGHT_SCALE_H
