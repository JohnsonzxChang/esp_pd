#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "ring_buffer.h"
#include "protocol.h"

#define PD_ADC_CHANNEL      ADC_CHANNEL_6    /* GPIO34 */
#define PD_SAMPLE_RATE_HZ   10000            /* 10 kHz */
#define PD_SAMPLE_PERIOD_US (1000000 / PD_SAMPLE_RATE_HZ)  /* 100 us */

void adc_sampler_init(ring_buf_t *adc_buf, QueueHandle_t mark_queue);
void adc_sampler_stop(void);
void adc_sampler_set_threshold(uint16_t thresh);
