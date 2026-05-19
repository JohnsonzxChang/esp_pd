#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/uart.h"
#include "adc_sampler.h"
#include "ring_buffer.h"
#include "protocol.h"

#define UART_PORT       UART_NUM_0
#define UART_BAUD       921600
#define UART_BUF_SIZE   2048
#define TX_BATCH_SIZE   64

static ring_buf_t    s_adc_ring_buf;
static QueueHandle_t s_mark_queue;

/* ---------- UART TX: ADC data + time marks ---------- */

static void uart_tx_task(void *arg)
{
    uint8_t tx_buf[TX_BATCH_SIZE * PROTO_DATA_SIZE];
    uint8_t mark_buf[PROTO_MARK_SIZE];
    uint16_t sample;
    time_mark_t mark;

    for (;;) {
        /* Priority: send pending time marks first */
        while (xQueueReceive(s_mark_queue, &mark, 0) == pdTRUE) {
            proto_build_mark(mark_buf, &mark);
            uart_write_bytes(UART_PORT, mark_buf, PROTO_MARK_SIZE);
        }

        /* Then batch-send ADC data */
        int count = 0;
        while (count < TX_BATCH_SIZE && ring_buf_get(&s_adc_ring_buf, &sample)) {
            proto_build_data(&tx_buf[count * PROTO_DATA_SIZE], sample);
            count++;
        }

        if (count > 0) {
            uart_write_bytes(UART_PORT, tx_buf, count * PROTO_DATA_SIZE);
        } else {
            vTaskDelay(1);
        }
    }
}

/* ---------- UART RX: single threshold command from PC ---------- */

static void uart_rx_task(void *arg)
{
    uint8_t cmd[PROTO_CMD_SIZE];
    uint16_t thresh;

    for (;;) {
        int len = uart_read_bytes(UART_PORT, &cmd[0], 1, portMAX_DELAY);
        if (len < 1 || cmd[0] != PROTO_SYNC_CMD)
            continue;
        len = uart_read_bytes(UART_PORT, &cmd[1], PROTO_CMD_SIZE - 1, pdMS_TO_TICKS(50));
        if (len < PROTO_CMD_SIZE - 1)
            continue;
        if (proto_parse_cmd(cmd, &thresh)) {
            adc_sampler_set_threshold(thresh);
            /* Send ACK back to PC */
            uint8_t ack[PROTO_ACK_SIZE];
            proto_build_ack(ack, thresh);
            uart_write_bytes(UART_PORT, ack, PROTO_ACK_SIZE);
        }
    }
}

/* ---------- app_main ---------- */

void app_main(void)
{
    uart_config_t uart_cfg = {
        .baud_rate  = UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT, UART_BUF_SIZE, UART_BUF_SIZE, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT, &uart_cfg));

    ring_buf_init(&s_adc_ring_buf);
    s_mark_queue = xQueueCreate(64, sizeof(time_mark_t));

    xTaskCreatePinnedToCore(uart_tx_task, "uart_tx", 4096, NULL, 10, NULL, 0);
    xTaskCreatePinnedToCore(uart_rx_task, "uart_rx", 2048, NULL, 5, NULL, 0);

    adc_sampler_init(&s_adc_ring_buf, s_mark_queue);
}
