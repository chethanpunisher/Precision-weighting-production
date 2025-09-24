#ifndef FILTER_H
#define FILTER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

// FIR Filter structure
typedef struct {
    float *coefficients;  // Filter coefficients
    int32_t *buffer;     // Circular buffer for input samples
    int length;          // Filter length (number of coefficients)
    int index;           // Current position in the buffer
} FIR_Filter_t;

// Moving Average Filter structure
typedef struct {
    int32_t *buffer;     // Circular buffer for input samples
    int length;          // Filter length (number of samples)
    int index;           // Current position in the buffer
    int32_t sum;         // Running sum of all values in buffer
    int count;           // Number of samples currently in buffer
    int32_t previousValue; // Previous filtered value for difference calculation
} MovingAverage_Filter_t;

// Exponential Moving Average Filter structure
typedef struct {
    float alpha;         // Smoothing factor (0 < alpha < 1)
    float emaValue;      // Current EMA value
    int isInitialized;   // Flag to check if filter is initialized
} EMA_Filter_t;

// FIR Filter functions
void FIR_Init(FIR_Filter_t *filter, float *coefficients, int32_t *buffer, int length);
int32_t FIR_Update(FIR_Filter_t *filter, int32_t input);

// Moving Average Filter functions
void MovingAverage_Init(MovingAverage_Filter_t *filter, int32_t *buffer, int length);
int32_t MovingAverage_Update(MovingAverage_Filter_t *filter, int32_t input);
int32_t MovingAverage_GetCurrent(MovingAverage_Filter_t *filter);
int32_t MovingAverage_GetDifference(MovingAverage_Filter_t *filter);

// EMA Filter functions
void EMA_Init(EMA_Filter_t *filter, float alpha);
int32_t EMA_Update(EMA_Filter_t *filter, int32_t input);
void EMA_SetAlpha(EMA_Filter_t *filter, float alpha);
void EMA_Reset(EMA_Filter_t *filter);

// Filter coefficients and lengths
extern const float fir_coefficients[];
#define FIR_LENGTH 5
#define MA_LENGTH 100 // Moving average window size

#ifdef __cplusplus
}
#endif

#endif // FILTER_H
