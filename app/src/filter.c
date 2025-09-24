#include "filter.h"

// Define filter coefficients for a simple low-pass filter
// This is a 5-tap moving average filter
const float fir_coefficients[] = {0.2f, 0.2f, 0.2f, 0.2f, 0.2f};

// Function to initialize FIR filter
void FIR_Init(FIR_Filter_t *filter, float *coefficients, int32_t *buffer, int length) {
    filter->coefficients = coefficients;
    filter->buffer = buffer;
    filter->length = length;
    filter->index = 0;
    
    // Initialize buffer to zero
    for(int i = 0; i < length; i++) {
        filter->buffer[i] = 0;
    }
}

// Function to apply FIR filter
int32_t FIR_Update(FIR_Filter_t *filter, int32_t input) {
    // Add new sample to buffer
    filter->buffer[filter->index] = input;
    
    // Calculate filtered output
    float output = 0.0f;
    int bufferIndex = filter->index;
    
    for(int i = 0; i < filter->length; i++) {
        output += filter->coefficients[i] * filter->buffer[bufferIndex];
        bufferIndex = (bufferIndex - 1 + filter->length) % filter->length;
    }
    
    // Update buffer index
    filter->index = (filter->index + 1) % filter->length;
    
    return (int32_t)output;
}

// Function to initialize Moving Average filter
void MovingAverage_Init(MovingAverage_Filter_t *filter, int32_t *buffer, int length) {
    filter->buffer = buffer;
    filter->length = length;
    filter->index = 0;
    filter->sum = 0;
    filter->count = 0;
    filter->previousValue = 0;
    
    // Initialize buffer to zero
    for(int i = 0; i < length; i++) {
        filter->buffer[i] = 0;
    }
}

// Function to apply Moving Average filter
int32_t MovingAverage_Update(MovingAverage_Filter_t *filter, int32_t input) {
    // Subtract the oldest value from sum
    filter->sum -= filter->buffer[filter->index];
    
    // Add new sample to buffer and sum
    filter->buffer[filter->index] = input;
    filter->sum += input;
    
    // Update buffer index
    filter->index = (filter->index + 1) % filter->length;
    
    // Update count (only increases until buffer is full)
    if (filter->count < filter->length) {
        filter->count++;
    }
    
    // Calculate current average
    int32_t currentValue = filter->sum / filter->count;
    
    // Store current value as previous for next iteration
    filter->previousValue = currentValue;
    
    return currentValue;
}

// Function to get the current MA value without updating previous
int32_t MovingAverage_GetCurrent(MovingAverage_Filter_t *filter) {
    return filter->sum / filter->count;
}

// Function to get the difference between current and previous MA values
int32_t MovingAverage_GetDifference(MovingAverage_Filter_t *filter) {
    int32_t currentValue = MovingAverage_GetCurrent(filter);
    return currentValue - filter->previousValue;
}

// Function to initialize EMA filter
void EMA_Init(EMA_Filter_t *filter, float alpha) {
    filter->alpha = alpha;
    filter->emaValue = 0.0f;
    filter->isInitialized = 0;
}

// Function to apply EMA filter
int32_t EMA_Update(EMA_Filter_t *filter, int32_t input) {
    if (!filter->isInitialized) {
        // Initialize with first value
        filter->emaValue = (float)input;
        filter->isInitialized = 1;
    } else {
        // Apply EMA formula: EMA = alpha * new_value + (1 - alpha) * previous_EMA
        filter->emaValue = filter->alpha * (float)input + (1.0f - filter->alpha) * filter->emaValue;
    }
    
    return (int32_t)filter->emaValue;
}

// Function to set EMA alpha value (0.0 < alpha < 1.0)
void EMA_SetAlpha(EMA_Filter_t *filter, float alpha) {
    if (alpha > 0.0f && alpha < 1.0f) {
        filter->alpha = alpha;
    }
}

// Function to reset EMA filter
void EMA_Reset(EMA_Filter_t *filter) {
    filter->emaValue = 0.0f;
    filter->isInitialized = 0;
}
