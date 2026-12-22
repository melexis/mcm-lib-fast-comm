/**
 * @file
 * @brief FAST transport layer.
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
 * @details Implementations of the FAST transport layer.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "fast_err.h"
#include "rmt_fast.h"
#include "fast_tl.h"

static const char *TAG = "fast-tl";

#define FAST_TL_MAX_DATA_LENGTH 4094u

#define FASTBTL_PCI_SF 0x00u
#define FASTBTL_PCI_FF 0x10u
#define FASTBTL_PCI_CF 0x20u
#define FASTBTL_PCI_LF 0x60u

#define FASTBTL_OPT_EXIT_FAST 0x40u
#define FASTBTL_OPT_RESP_REQ  0x80u

typedef enum {
    sf_pci = 0,
    sf_data_0,
    sf_data_1,
    sf_data_2,
    sf_data_3,
    sf_data_4,
    sf_max_len
} single_frame_bits;

typedef enum {
    ff_pci = 0,
    ff_ext_pci,
    ff_data_0,
    ff_data_1,
    ff_data_2,
    ff_data_3,
    ff_max_len
} first_frame_bits;

typedef enum {
    cf_pci = 0,
    cf_data_0,
    cf_data_1,
    cf_data_2,
    cf_data_3,
    cf_data_4,
    cf_data_5,
    cf_max_len
} cont_frame_bits;

typedef enum {
    lf_pci = 0,
    lf_data_0,
    lf_data_1,
    lf_data_2,
    lf_data_3,
    lf_data_4,
    lf_data_5,
    lf_max_len
} last_frame_bits;

static const uint8_t CRC_FastLIN[256] = {
    0, 199, 103, 160, 206, 9, 169, 110, 117, 178, 18, 213, 187, 124, 220, 27,
    234, 45, 141, 74, 36, 227, 67, 132, 159, 88, 248, 63, 81, 150, 54, 241,
    61, 250, 90, 157, 243, 52, 148, 83, 72, 143, 47, 232, 134, 65, 225, 38,
    215, 16, 176, 119, 25, 222, 126, 185, 162, 101, 197, 2, 108, 171, 11, 204,
    122, 189, 29, 218, 180, 115, 211, 20, 15, 200, 104, 175, 193, 6, 166, 97,
    144, 87, 247, 48, 94, 153, 57, 254, 229, 34, 130, 69, 43, 236, 76, 139,
    71, 128, 32, 231, 137, 78, 238, 41, 50, 245, 85, 146, 252, 59, 155, 92,
    173, 106, 202, 13, 99, 164, 4, 195, 216, 31, 191, 120, 22, 209, 113, 182,
    244, 51, 147, 84, 58, 253, 93, 154, 129, 70, 230, 33, 79, 136, 40, 239,
    30, 217, 121, 190, 208, 23, 183, 112, 107, 172, 12, 203, 165, 98, 194, 5,
    201, 14, 174, 105, 7, 192, 96, 167, 188, 123, 219, 28, 114, 181, 21, 210,
    35, 228, 68, 131, 237, 42, 138, 77, 86, 145, 49, 246, 152, 95, 255, 56,
    142, 73, 233, 46, 64, 135, 39, 224, 251, 60, 156, 91, 53, 242, 82, 149,
    100, 163, 3, 196, 170, 109, 205, 10, 17, 214, 118, 177, 223, 24, 184, 127,
    179, 116, 212, 19, 125, 186, 26, 221, 198, 1, 161, 102, 8, 207, 111, 168,
    89, 158, 62, 249, 151, 80, 240, 55, 44, 235, 75, 140, 226, 37, 133, 66
};

static uint8_t fast_calc_checksum(const uint8_t *data, size_t len) {
    uint8_t checksum = 0u;
    for (size_t i = 0; i < len; i++) {
        checksum = CRC_FastLIN[checksum ^ data[i]];
    }
    return checksum;
}

static void fast_delay_us(uint32_t delay_us) {
    if (delay_us == 0u) {
        return;
    }
    int64_t deadline = esp_timer_get_time() + (int64_t)delay_us;
    uint32_t tick_us = 1000000u / CONFIG_FREERTOS_HZ;
    if ((tick_us > 0u) && (delay_us >= (tick_us * 2u))) {
        TickType_t ticks = (TickType_t)((delay_us / tick_us) - 1u);
        if (ticks > 0u) {
            vTaskDelay(ticks);
        }
    }
    int64_t remaining = deadline - esp_timer_get_time();
    if (remaining > 0) {
        esp_rom_delay_us((uint32_t)remaining);
    }
}

static fast_err_t fast_put_raw(bool sof_enable, const uint8_t *data, size_t data_len, uint32_t baudrate) {
    if (data_len + 1u > 16u) {
        return FAST_FAIL_TL_INV_DATALEN;
    }
    if (rmt_fast_set_bitrate(baudrate) != ESP_OK) {
        return FAST_FAIL_INTERNAL;
    }

    uint8_t frame[16];
    memcpy(frame, data, data_len);
    frame[data_len] = fast_calc_checksum(data, data_len);

    esp_err_t err = rmt_fast_send_frame(sof_enable, frame, data_len + 1u);
    if (err == ESP_ERR_TIMEOUT) {
        return FAST_FAIL_RX_TIMEOUT;
    } else if (err != ESP_OK) {
        return FAST_FAIL_TX_COLLISION;
    }
    return FAST_OK;
}

static fast_err_t fast_get_raw_first(uint8_t *data, size_t *data_len, uint32_t baudrate) {
    if (rmt_fast_set_bitrate(baudrate) != ESP_OK) {
        return FAST_FAIL_INTERNAL;
    }

    uint8_t frame[16] = {0};
    size_t n = rmt_fast_receive_message(1u, &frame[0]);
    if (n != 1u) {
        ESP_LOGE(TAG, "S2M PCI receive timeout (got %u bytes)", (unsigned)n);
        return FAST_FAIL_RX_TIMEOUT;
    }

    size_t rem_len = 0u;
    if ((frame[0] & 0x70u) == 0x00u) {
        rem_len = (size_t)(frame[0] & 0x0Fu);
        if ((rem_len < 2u) || (rem_len > (size_t)sf_max_len)) {
            ESP_LOGE(TAG, "S2M invalid SF PCI: 0x%02x", frame[0]);
            return FAST_FAIL_TL_INV_PCI;
        }
    } else if ((frame[0] & 0xF0u) == 0x10u) {
        rem_len = (size_t)ff_max_len;
    } else {
        ESP_LOGE(TAG, "S2M invalid PCI: 0x%02x", frame[0]);
        return FAST_FAIL_TL_INV_PCI;
    }

    n = rmt_fast_receive_message(rem_len, &frame[1]);
    if (n != rem_len) {
        ESP_LOGE(TAG, "S2M payload receive timeout: expected %u, got %u (PCI=0x%02x)",
                 (unsigned)rem_len, (unsigned)n, frame[0]);
        return FAST_FAIL_RX_TIMEOUT;
    }

    uint8_t expected_crc = fast_calc_checksum(frame, rem_len);
    if (frame[rem_len] != expected_crc) {
        ESP_LOGE(TAG, "S2M CRC mismatch: expected 0x%02x, got 0x%02x (PCI=0x%02x)",
                 expected_crc, frame[rem_len], frame[0]);
        return FAST_FAIL_CHECKSUM;
    }

    memcpy(data, frame, rem_len);
    *data_len = rem_len;
    return FAST_OK;
}

static fast_err_t fast_get_raw_cf(uint8_t *data, size_t *data_len, uint32_t baudrate) {
    if (rmt_fast_set_bitrate(baudrate) != ESP_OK) {
        return FAST_FAIL_INTERNAL;
    }

    uint8_t frame[16] = {0};
    size_t total_len = (size_t)cf_max_len + 1u;
    size_t n = rmt_fast_receive_message(total_len, frame);
    if (n != total_len) {
        return FAST_FAIL_RX_TIMEOUT;
    }

    uint8_t expected_crc = fast_calc_checksum(frame, cf_max_len);
    if (frame[cf_max_len] != expected_crc) {
        return FAST_FAIL_CHECKSUM;
    }

    memcpy(data, frame, cf_max_len);
    *data_len = cf_max_len;
    return FAST_OK;
}

fast_err_t fast_ld_send_message(const uint8_t *data,
                                size_t data_length,
                                uint32_t baudrate,
                                uint32_t inter_frame,
                                bool exit_fast,
                                bool expect_response) {
    if ((data == NULL) || (data_length == 0u) || (data_length > FAST_TL_MAX_DATA_LENGTH)) {
        return FAST_FAIL_TL_INV_DATALEN;
    }

    uint8_t options = (exit_fast ? FASTBTL_OPT_EXIT_FAST : 0u) |
                      (expect_response ? FASTBTL_OPT_RESP_REQ : 0u);

    if (data_length <= (size_t)(sf_max_len - sf_data_0)) {
        uint8_t sf_data[sf_max_len];
        sf_data[sf_pci] = FASTBTL_PCI_SF | (uint8_t)(data_length + 1u) | options;
        for (size_t i = 0; i < data_length; i++) {
            sf_data[sf_data_0 + i] = data[i];
        }
        return fast_put_raw(true, sf_data, data_length + 1u, baudrate);
    }

    size_t ff_payload_cap = (size_t)(ff_max_len - ff_data_0);
    size_t cf_payload_cap = (size_t)(cf_max_len - cf_data_0);
    size_t remaining = data_length - ff_payload_cap;
    size_t cf_count = (remaining + cf_payload_cap - 1u) / cf_payload_cap;
    size_t frames_to_send = 1u + cf_count;
    size_t data_byte_nr = 0u;

    for (size_t i = 0u; i < frames_to_send; i++) {
        fast_err_t stat;

        if (i == 0u) {
            uint8_t ff_data[ff_max_len];
            ff_data[ff_pci] = FASTBTL_PCI_FF | (uint8_t)(((data_length + 1u) >> 8) & 0x0Fu);
            ff_data[ff_ext_pci] = (uint8_t)((data_length + 1u) & 0xFFu);
            for (size_t byte_nr = 0u; byte_nr < ff_payload_cap; byte_nr++) {
                ff_data[ff_data_0 + byte_nr] = data[data_byte_nr++];
            }
            stat = fast_put_raw(true, ff_data, ff_max_len, baudrate);
        } else if (i == (frames_to_send - 1u)) {
            uint8_t lf_data[lf_max_len];
            size_t last_payload = data_length - data_byte_nr;
            lf_data[lf_pci] = FASTBTL_PCI_LF | (uint8_t)(i & 0x0Fu) | options;
            for (size_t byte_nr = 0u; byte_nr < (size_t)(lf_max_len - lf_data_0); byte_nr++) {
                if (byte_nr < last_payload) {
                    lf_data[lf_data_0 + byte_nr] = data[data_byte_nr++];
                } else {
                    lf_data[lf_data_0 + byte_nr] = 0xFFu;
                }
            }
            stat = fast_put_raw(false, lf_data, lf_max_len, baudrate);
        } else {
            uint8_t cf_data[cf_max_len];
            cf_data[cf_pci] = FASTBTL_PCI_CF | (uint8_t)(i & 0x0Fu);
            for (size_t byte_nr = 0u; byte_nr < cf_payload_cap; byte_nr++) {
                if (data_byte_nr < data_length) {
                    cf_data[cf_data_0 + byte_nr] = data[data_byte_nr];
                }
                data_byte_nr++;
            }
            stat = fast_put_raw(false, cf_data, cf_max_len, baudrate);
        }

        if (stat != FAST_OK) {
            ESP_LOGE(TAG, "Frame %u transmission failed: %d", (unsigned)i, stat);
            return stat;
        }

        if ((i + 1u) < frames_to_send) {
            fast_delay_us(inter_frame);
        }
    }

    return FAST_OK;
}

fast_err_t fast_ld_receive_message(uint8_t **data,
                                   size_t *data_length,
                                   uint32_t baudrate,
                                   uint32_t inter_frame) {
    if ((data == NULL) || (data_length == NULL)) {
        return FAST_FAIL_INTERNAL;
    }

    *data = NULL;
    *data_length = 0u;

    fast_delay_us(150u);

    uint8_t ff_data[16] = {0};
    size_t ff_len = 0u;
    fast_err_t stat = fast_get_raw_first(ff_data, &ff_len, baudrate);
    if (stat != FAST_OK) {
        return stat;
    }

    if ((ff_data[sf_pci] & 0x70u) == 0x00u) {
        size_t len = (size_t)(ff_data[sf_pci] & 0x0Fu) - 1u;
        uint8_t *payload = (uint8_t *)calloc(len, sizeof(uint8_t));
        if (payload == NULL) {
            return FAST_FAIL_INTERNAL;
        }
        memcpy(payload, &ff_data[sf_data_0], len);
        *data = payload;
        *data_length = len;
        return FAST_OK;
    }

    if ((ff_data[ff_pci] & 0xF0u) == 0x10u) {
        size_t ff_payload_cap = (size_t)(ff_max_len - ff_data_0);
        size_t cf_payload_cap = (size_t)(cf_max_len - cf_data_0);
        size_t raw_len = (((size_t)(ff_data[ff_pci] & 0x0Fu)) << 8) + (size_t)ff_data[ff_ext_pci];
        if (raw_len <= ff_payload_cap) {
            return FAST_FAIL_TL_INV_DATALEN;
        }
        size_t len = raw_len - 1u;
        if ((len < ff_payload_cap) || (len > FAST_TL_MAX_DATA_LENGTH)) {
            return FAST_FAIL_TL_INV_DATALEN;
        }

        uint8_t *payload = (uint8_t *)calloc(len, sizeof(uint8_t));
        if (payload == NULL) {
            return FAST_FAIL_INTERNAL;
        }

        memcpy(payload, &ff_data[ff_data_0], ff_payload_cap);

        size_t data_byte_nr = ff_payload_cap;
        size_t frames_to_recv = ((len - ff_payload_cap) + cf_payload_cap - 1u) / cf_payload_cap;

        for (size_t i = 0u; i < frames_to_recv; i++) {
            uint8_t cf_data[16] = {0};
            size_t cf_len = 0u;
            stat = fast_get_raw_cf(cf_data, &cf_len, baudrate);
            fast_delay_us(inter_frame);

            if (stat != FAST_OK) {
                free(payload);
                return stat;
            }

            uint8_t pci_type = cf_data[cf_pci] & 0xF0u;
            uint8_t pci_cnt = cf_data[cf_pci] & 0x0Fu;
            uint8_t expected_cnt = (uint8_t)((i + 1u) & 0x0Fu);
            bool valid_type = (pci_type == FASTBTL_PCI_CF) ||
                              ((i == (frames_to_recv - 1u)) && (pci_type == FASTBTL_PCI_LF));
            if ((!valid_type) || (pci_cnt != expected_cnt)) {
                free(payload);
                return FAST_FAIL_TL_INV_PCI;
            }

            for (size_t z = 0u; z < cf_payload_cap; z++) {
                if (data_byte_nr < len) {
                    payload[data_byte_nr] = cf_data[cf_data_0 + z];
                }
                data_byte_nr++;
            }
        }

        *data = payload;
        *data_length = len;
        return FAST_OK;
    }

    return FAST_FAIL_TL_INV_PCI;
}
