/**
 * @file
 * @brief RMT FAST frame transmitter definitions.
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
 * @details Definitions of the RMT FAST frame transmitter module.
 * @{
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Initialize the RMT FAST module.
 *
 * @param[in]  tx_gpio  gpio pin for the transmitter.
 * @param[in]  rx_gpio  gpio pin for the receiver.
 * @returns  error code representing the result of the action.
 */
esp_err_t rmt_fast_init(gpio_num_t tx_gpio, gpio_num_t rx_gpio);

/** De-initialize the RMT FAST module.
 *
 * @returns  error code representing the result of the action.
 */
esp_err_t rmt_fast_deinit(void);

/** Enable the RMT FAST module.
 *
 * @returns  error code representing the result of the action.
 */
esp_err_t rmt_fast_enable(void);

/** Disable the RMT FAST module.
 *
 * @returns  error code representing the result of the action.
 */
esp_err_t rmt_fast_disable(void);

/** Configure the average bitrate of the RMT FAST module.
 *
 * @param[in]  bitrate  bitrate to be applied for the communication [bps].
 * @returns  error code representing the result of the action.
 */
esp_err_t rmt_fast_set_bitrate(uint32_t bitrate);

/** Send a FAST frame with optional Start-Of-Frame (SOF) pulse.
 *
 * @param[in]  sof_enable  whether to prepend a Start-Of-Frame pulse.
 * @param[in]  data  bytes to transmit.
 * @param[in]  len  number of bytes to transmit.
 * @returns  error code representing the result of the action.
 */
esp_err_t rmt_fast_send_frame(bool sof_enable, const uint8_t *data, size_t len);

esp_err_t rmt_fast_send_message(uint8_t *data, size_t len);

size_t rmt_fast_receive_message(size_t expected_len, uint8_t *out);

/** @} */

#ifdef __cplusplus
}
#endif
