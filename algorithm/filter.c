#include "filter.h"
#include <stdint.h>

#define FILTER_N 16

uint16_t adc_filter(uint16_t new_val){
    static uint16_t buf[FILTER_N] = {0};
    static uint8_t count = 0;
    static uint8_t idx = 0;
    static uint32_t sum = 0;

    sum -= buf[idx];
    buf[idx] = new_val;
    sum += new_val;
    idx++;

    if(count < FILTER_N){
        count++;
    }

    if(idx >= FILTER_N){
        idx = 0;
    }

    return (uint16_t)(sum / count);
}