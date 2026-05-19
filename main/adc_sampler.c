#include "esp_timer.h"
#include "esp_adc/adc_oneshot.h"
#include "adc_sampler.h"

static adc_oneshot_unit_handle_t s_adc_handle;
static esp_timer_handle_t        s_sample_timer;
static ring_buf_t               *s_ring_buf;
static QueueHandle_t             s_mark_queue;

static volatile uint16_t s_threshold = 2048;
static volatile bool     s_is_bright = false;
static volatile bool     s_enabled   = false;

void adc_sampler_set_threshold(uint16_t thresh)
{
    s_threshold = thresh;
    s_is_bright = false;
    s_enabled   = true;
}

static void sample_timer_cb(void *arg)
{
    int raw = 0;
    if (adc_oneshot_read(s_adc_handle, PD_ADC_CHANNEL, &raw) != ESP_OK)
        return;

    uint16_t val = (uint16_t)raw;
    ring_buf_put(s_ring_buf, val);

    if (!s_enabled)
        return;

    /* Latch-based edge detection on single threshold */
    if (!s_is_bright && val >= s_threshold) {
        s_is_bright = true;
        time_mark_t mark = { .type = MARK_RISING, .adc_val = val };
        xQueueSend(s_mark_queue, &mark, 0);
    } else if (s_is_bright && val < s_threshold) {
        s_is_bright = false;
        time_mark_t mark = { .type = MARK_FALLING, .adc_val = val };
        xQueueSend(s_mark_queue, &mark, 0);
    }
}

void adc_sampler_init(ring_buf_t *adc_buf, QueueHandle_t mark_queue)
{
    s_ring_buf   = adc_buf;
    s_mark_queue = mark_queue;

    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &s_adc_handle));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle, PD_ADC_CHANNEL, &chan_cfg));

    esp_timer_create_args_t timer_args = {
        .callback = sample_timer_cb,
        .name     = "adc_sample",
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &s_sample_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(s_sample_timer, PD_SAMPLE_PERIOD_US));
}

void adc_sampler_stop(void)
{
    esp_timer_stop(s_sample_timer);
    esp_timer_delete(s_sample_timer);
    adc_oneshot_del_unit(s_adc_handle);
}
