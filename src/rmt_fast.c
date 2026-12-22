/**
 * @file
 * @brief RMT FAST frame transmitter
 * @internal
 *
 * @copyright (C) 2026 Melexis N.V.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * @endinternal
 *
 * @ingroup lib_fast_comm
 *
 * @details Implementations of the RMT FAST frame transmitter.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_log.h"

#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_encoder.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"

#include "rmt_fast.h"

static const char *TAG = "rmt_fast";

/** RMT module clock (80MHz = 12.5ns units)
 * 150kbps = 6.67us/bit ==> 1/3time = 2.22us
 * 25kbps = 40us/bit ==> 1/3time = 13.33us
 */
static uint32_t rmt_resolution_hz = 20000000u;

/** Maximum number of bytes in a frame */
#define MAX_FRAME_BYTES 16

/** RX symbols buffer size (8 symbols per byte with some margin) */
#define RX_SYMBOL_BUF (10 * MAX_FRAME_BYTES)

/** RMT FAST bit timings structure */
typedef struct {
    uint32_t t_bit_ticks;     /**< number of clock ticks in 1 bit */
    uint32_t t_low_1;         /**< number of clock ticks for a 1 bit low period */
    uint32_t t_high_1;        /**< number of clock ticks for a 1 bit high period */
    uint32_t t_low_0;         /**< number of clock ticks for a 0 bit low period */
    uint32_t t_high_0;        /**< number of clock ticks for a 0 bit high period */
    uint32_t t_inter_byte;    /**< number of clock ticks for the inter byte time */
    uint32_t threshold;       /**< decision threshold in ticks between 1 and 0 low pulse */
    uint32_t rx_min_ns;       /**< minimum pulse time in ns for RX filter */
    uint32_t rx_max_ns;       /**< maximum pulse time in ns for RX idle threshold */
} rmt_fast_timings_t;         /**< RMT FAST bit timings structure type */

/** FAST protocol message structure */
typedef union {
    uint8_t raw[1 + MAX_FRAME_BYTES];
    struct __attribute__((packed)) {
        uint8_t sof_enable;
        uint8_t data[MAX_FRAME_BYTES];
    };
} fast_tx_item_t;             /**< FAST protocol message structure type */

/** RMT FAST driver state structure */
typedef struct {
    rmt_fast_timings_t timings;

    gpio_num_t tx_gpio;
    gpio_num_t rx_gpio;

    rmt_channel_handle_t tx_channel;
    rmt_channel_handle_t rx_channel;
    rmt_encoder_handle_t tx_encoder;

    SemaphoreHandle_t rx_done_sem;
    QueueHandle_t rx_queue;

    bool expect_sof;
    uint8_t rx_buffer[MAX_FRAME_BYTES];
    size_t rx_len;
} rmt_fast_driver_t;          /**< RMT FAST driver state structure type */

/** RMT FAST driver state object */
static rmt_fast_driver_t g_drv;


/** Compute the number of ticks per symbol for a given bitrate.
 *
 * @param[out]  timings  object to store the computed timings.
 * @param[in]  bitrate  bitrate to compute timings for.
 */
static void compute_timings(rmt_fast_timings_t *timings, uint32_t bitrate);

/** Create a RMT symbol.
 *
 * @param[in]  low  number of ticks for bus low time.
 * @param[in]  high  number of ticks for bus high time.
 * @returns  generated RMT symbol.
 */
static inline rmt_symbol_word_t make_symbol(uint32_t low, uint32_t high);

/** Simple encoder callback implementation
 */
static size_t rmt_fast_encode_cb(const void *data,
                                 size_t data_size,
                                 size_t symbols_written,
                                 size_t symbols_free,
                                 rmt_symbol_word_t *symbols,
                                 bool *done,
                                 void *arg);

/** Decode received RMT symbols
 *
 * @param[in]  symbols  received RMT symbols to be decoded into a message.
 * @param[in]  count  number of symbols to decode.
 * @param[in]  driver_state  RMT driver state object.
 * @returns  number of bytes decoded.
 */
static size_t rmt_fast_decode_symbols(const rmt_symbol_word_t *symbols, size_t count, rmt_fast_driver_t *driver_state);

/** RMT RX done callback.
 *
 * @warning method is called in ISR context.
 */
static bool rmt_fast_rx_done_callback(rmt_channel_handle_t channel,
                                      const rmt_rx_done_event_data_t *edata,
                                      void *user_ctx);


static void compute_timings(rmt_fast_timings_t *timings, uint32_t bitrate) {
    uint32_t ticks = rmt_resolution_hz / bitrate;
    if (timings->t_bit_ticks != ticks) {
        timings->threshold = (ticks * 2u) / 3u;
    }
    timings->t_bit_ticks = ticks;
    timings->t_low_1  = ticks / 3;
    timings->t_high_1 = ticks - timings->t_low_1;
    timings->t_low_0  = (ticks * 2) / 3;
    timings->t_high_0 = ticks - timings->t_low_0;
    /* Minimum 20 us (400 ticks @ 20 MHz) inter-byte space, matching PRU master */
    timings->t_inter_byte = (ticks > 400u) ? ticks : 400u;
    timings->rx_min_ns = 100u;
    uint32_t inter_byte_ns = (timings->t_inter_byte * 1000u) / 20u;
    timings->rx_max_ns = (uint32_t)((2000000000ULL / bitrate) + inter_byte_ns + 15000u);
}

static inline rmt_symbol_word_t make_symbol(uint32_t low, uint32_t high) {
    return (rmt_symbol_word_t){
               .level0 = 1,
               .duration0 = low,
               .level1 = 0,
               .duration1 = high,
    };
}

static size_t IRAM_ATTR rmt_fast_encode_cb(const void *data,
                                           size_t data_size,
                                           size_t symbols_written,
                                           size_t symbols_free,
                                           rmt_symbol_word_t *symbols,
                                           bool *done,
                                           void *arg) {
    rmt_fast_driver_t *d = (rmt_fast_driver_t *)arg;

    if (!data || data_size <= (sizeof(fast_tx_item_t) - MAX_FRAME_BYTES)) {
        *done = true;
        return 0;
    }

    const fast_tx_item_t *item = (const fast_tx_item_t *)data;
    bool sof_enable = item->sof_enable != 0u;
    size_t data_len = data_size - (sizeof(fast_tx_item_t) - MAX_FRAME_BYTES);
    size_t total_symbols = (sof_enable ? 1u : 0u) + (data_len * 8u);

    size_t encoded = 0;
    while ((encoded < symbols_free) && ((symbols_written + encoded) < total_symbols)) {
        size_t pos = symbols_written + encoded;

        if (sof_enable) {
            if (pos == 0u) {
                symbols[encoded++] = make_symbol(d->timings.t_bit_ticks * 2u,
                                                 d->timings.t_bit_ticks + d->timings.t_inter_byte);
                continue;
            }
            pos -= 1u;
        }

        size_t byte_idx = pos / 8u;
        size_t bit_idx = pos % 8u;

        uint8_t byte = item->data[byte_idx];
        bool bit = (byte & (1u << bit_idx)) != 0u;
        uint32_t low = bit ? d->timings.t_low_1 : d->timings.t_low_0;
        uint32_t high = bit ? d->timings.t_high_1 : d->timings.t_high_0;

        if ((bit_idx == 7u) && ((byte_idx + 1u) < data_len)) {
            high += d->timings.t_inter_byte;
        }

        symbols[encoded++] = make_symbol(low, high);
    }

    if ((symbols_written + encoded) >= total_symbols) {
        *done = true;
    }

    return encoded;
}

static size_t rmt_fast_decode_symbols(const rmt_symbol_word_t *symbols, size_t count, rmt_fast_driver_t *driver_state) {
    uint32_t threshold = driver_state->timings.threshold;
    uint8_t current = 0u;
    uint8_t bit_pos = 0u;
    size_t byte_idx = 0;

    for (size_t i = 0; i < count; i++) {
        uint32_t low = symbols[i].duration0;

        if ((i == 0u) && driver_state->expect_sof && (low > (driver_state->timings.t_bit_ticks * 3u) / 2u)) {
            if (((i + 1u) < count) && ((symbols[i + 1u].duration0 + symbols[i + 1u].duration1) > 0u)) {
                uint32_t t_bit = driver_state->timings.t_bit_ticks;
                uint32_t skew = (low > (2u * t_bit)) ? (low - (2u * t_bit)) : 0u;
                if (skew < (t_bit / 2u)) {
                    threshold = (t_bit / 2u) + skew;
                    driver_state->timings.threshold = threshold;
                }
            }
            current = 0u;
            bit_pos = 0u;
            byte_idx = 0;
            continue;
        }

        /* Handle merged consecutive '0' bits if RC rise time prevented crossing V_IH before next bit */
        uint32_t merge_limit = driver_state->timings.t_bit_ticks + (threshold / 2u);
        while ((low >= merge_limit) && (bit_pos < 7u)) {
            bit_pos++;
            low -= driver_state->timings.t_bit_ticks;
        }

        bool bit = (low < threshold);
        current |= ((uint8_t)bit << bit_pos);
        bit_pos++;

        if (bit_pos == 8u) {
            if (byte_idx < MAX_FRAME_BYTES) {
                driver_state->rx_buffer[byte_idx++] = current;
            }
            current = 0u;
            bit_pos = 0u;
        }
    }

    driver_state->rx_len = byte_idx;

    return byte_idx;
}

static bool rmt_fast_rx_done_callback(rmt_channel_handle_t channel,
                                      const rmt_rx_done_event_data_t *edata,
                                      void *user_ctx) {
    rmt_fast_driver_t *driver_state = (rmt_fast_driver_t *)user_ctx;

    rmt_fast_decode_symbols(edata->received_symbols, edata->num_symbols, driver_state);

    BaseType_t hp_task_woken = pdFALSE;
    xSemaphoreGiveFromISR(driver_state->rx_done_sem, &hp_task_woken);

    return hp_task_woken == pdTRUE;
}


esp_err_t rmt_fast_init(void) {
    g_drv.tx_gpio = (gpio_num_t)CONFIG_FAST_PHY_TX;
    g_drv.rx_gpio = (gpio_num_t)CONFIG_FAST_PHY_RX;

    compute_timings(&g_drv.timings, 115000u);

    g_drv.rx_done_sem = xSemaphoreCreateBinary();
    if (!g_drv.rx_done_sem) {
        ESP_LOGE(TAG, "Failed to create RX done semaphore");
        return ESP_ERR_NO_MEM;
    }

    rmt_simple_encoder_config_t enc_cfg = {
        .callback = rmt_fast_encode_cb,
        .arg = &g_drv,
    };
    esp_err_t err = rmt_new_simple_encoder(&enc_cfg, &g_drv.tx_encoder);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create simple encoder: %d", err);
        vSemaphoreDelete(g_drv.rx_done_sem);
        g_drv.rx_done_sem = NULL;
        return err;
    }

    return ESP_OK;
}

esp_err_t rmt_fast_deinit(void) {
    (void)rmt_fast_disable();

    if (g_drv.tx_encoder) {
        (void)rmt_del_encoder(g_drv.tx_encoder);
        g_drv.tx_encoder = NULL;
    }

    if (g_drv.rx_done_sem) {
        vSemaphoreDelete(g_drv.rx_done_sem);
        g_drv.rx_done_sem = NULL;
    }

    return ESP_OK;
}

esp_err_t rmt_fast_enable(void) {
    (void)rmt_fast_disable();

    rmt_tx_channel_config_t tx_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = g_drv.tx_gpio,
        .mem_block_symbols = 192,
        .resolution_hz = rmt_resolution_hz,
        .trans_queue_depth = 4,
#if (CONFIG_FAST_PHY_TX_INVERT)
        .flags.invert_out = true,
#endif
    };
    esp_err_t err = rmt_new_tx_channel(&tx_cfg, &g_drv.tx_channel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create TX channel: %d", err);
        return err;
    }

    err = rmt_enable(g_drv.tx_channel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable TX channel: %d", err);
        (void)rmt_fast_disable();
        return err;
    }

    rmt_rx_channel_config_t rx_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = g_drv.rx_gpio,
        .resolution_hz = rmt_resolution_hz,
        .mem_block_symbols = 192,
    };
    err = rmt_new_rx_channel(&rx_cfg, &g_drv.rx_channel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create RX channel: %d", err);
        (void)rmt_fast_disable();
        return err;
    }

    rmt_rx_event_callbacks_t cbs = {
        .on_recv_done = rmt_fast_rx_done_callback,
    };
    err = rmt_rx_register_event_callbacks(g_drv.rx_channel, &cbs, &g_drv);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register RX callbacks: %d", err);
        (void)rmt_fast_disable();
        return err;
    }

    err = rmt_enable(g_drv.rx_channel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable RX channel: %d", err);
        (void)rmt_fast_disable();
        return err;
    }

    return ESP_OK;
}

esp_err_t rmt_fast_disable(void) {
    if (g_drv.rx_channel) {
        (void)rmt_disable(g_drv.rx_channel);
        (void)rmt_del_channel(g_drv.rx_channel);
        g_drv.rx_channel = NULL;
    }

    if (g_drv.tx_channel) {
        (void)rmt_disable(g_drv.tx_channel);
        (void)rmt_del_channel(g_drv.tx_channel);
        g_drv.tx_channel = NULL;
    }

    if ((g_drv.tx_gpio != GPIO_NUM_NC) && (g_drv.tx_gpio < GPIO_NUM_MAX)) {
#if (CONFIG_FAST_PHY_TX_INVERT)
        (void)gpio_set_level(g_drv.tx_gpio, 1u);
#else
        (void)gpio_set_level(g_drv.tx_gpio, 0u);
#endif
        (void)gpio_set_direction(g_drv.tx_gpio, GPIO_MODE_OUTPUT);
    }

    return ESP_OK;
}

esp_err_t rmt_fast_set_bitrate(uint32_t bitrate) {
    if ((bitrate > 150000u) || (bitrate < 10000u)) {
        return ESP_FAIL;
    }
    compute_timings(&g_drv.timings, bitrate);
    return ESP_OK;
}

esp_err_t rmt_fast_send_frame(bool sof_enable, const uint8_t *data, size_t data_len) {
    if (data_len > MAX_FRAME_BYTES) {
        return ESP_FAIL;
    }

    fast_tx_item_t item;
    memset(&item, 0, sizeof(fast_tx_item_t));
    item.sof_enable = sof_enable;
    memcpy(&item.data[0], data, data_len);

    g_drv.expect_sof = sof_enable;
    g_drv.rx_len = 0u;
    (void)xSemaphoreTake(g_drv.rx_done_sem, 0);

    rmt_transmit_config_t tx_cfg = {
        .loop_count = 0,
    };

    /* Start RX before TX for loopback capture */
    rmt_receive_config_t rx_cfg = {
        .signal_range_min_ns = g_drv.timings.rx_min_ns,
        .signal_range_max_ns = g_drv.timings.rx_max_ns,
    };
    static rmt_symbol_word_t rx_buf[RX_SYMBOL_BUF];
    rmt_receive(g_drv.rx_channel, rx_buf, sizeof(rx_buf), &rx_cfg);

    rmt_transmit(g_drv.tx_channel, g_drv.tx_encoder, &item.raw[0], data_len + 1, &tx_cfg);

    if (xSemaphoreTake(g_drv.rx_done_sem, pdMS_TO_TICKS(100)) == pdTRUE) {
        (void)rmt_tx_wait_all_done(g_drv.tx_channel, 100);
        ESP_LOGD(TAG, "Loopback RX decoded %u bytes:", (unsigned)g_drv.rx_len);
        ESP_LOG_BUFFER_HEX_LEVEL(TAG, g_drv.rx_buffer, g_drv.rx_len, ESP_LOG_DEBUG);
        if (g_drv.rx_len < data_len) {
            ESP_LOGE(TAG, "Loopback short read: expected %u, got %u", (unsigned)data_len, (unsigned)g_drv.rx_len);
            return ESP_FAIL;
        }
        if (memcmp(data, g_drv.rx_buffer, data_len) != 0) {
            ESP_LOGE(TAG, "Loopback data mismatch");
            return ESP_FAIL;
        }
    } else {
        (void)rmt_tx_wait_all_done(g_drv.tx_channel, 100);
        ESP_LOGE(TAG, "Loopback RX timeout");
        return ESP_ERR_TIMEOUT;
    }

    return ESP_OK;
}

esp_err_t rmt_fast_send_message(uint8_t *data, size_t data_len) {
    return rmt_fast_send_frame(true, data, data_len);
}

size_t rmt_fast_receive_message(size_t expected_len, uint8_t *out) {
    if (expected_len > MAX_FRAME_BYTES) {
        return ESP_FAIL;
    }

    fast_tx_item_t item;
    memset(&item, 0xffu, sizeof(fast_tx_item_t));
    item.sof_enable = false;

    g_drv.expect_sof = false;
    g_drv.rx_len = 0u;
    (void)xSemaphoreTake(g_drv.rx_done_sem, 0);

    rmt_transmit_config_t tx_cfg = {
        .loop_count = 0,
    };

    /* Start RX before TX for response capture */
    rmt_receive_config_t rx_cfg = {
        .signal_range_min_ns = g_drv.timings.rx_min_ns,
        .signal_range_max_ns = g_drv.timings.rx_max_ns,
    };
    static rmt_symbol_word_t rx_buf[RX_SYMBOL_BUF];
    rmt_receive(g_drv.rx_channel, rx_buf, sizeof(rx_buf), &rx_cfg);

    rmt_transmit(g_drv.tx_channel, g_drv.tx_encoder, &item.raw[0], expected_len + 1, &tx_cfg);

    if (xSemaphoreTake(g_drv.rx_done_sem, pdMS_TO_TICKS(100)) == pdTRUE) {
        (void)rmt_tx_wait_all_done(g_drv.tx_channel, 100);
        size_t n = g_drv.rx_len;
        if (n > expected_len) {
            n = expected_len;
        }
        memcpy(out, g_drv.rx_buffer, n);
        return n;
    }

    (void)rmt_tx_wait_all_done(g_drv.tx_channel, 100);
    return 0;
}
