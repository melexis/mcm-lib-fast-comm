/**
 * @file
 * @brief FAST transport layer definitions.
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
 * @details Definitions of the FAST transport layer module.
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "fast_err.h"
#include "rmt_fast.h"

/** Send a master request message to a slave on the FAST bus
 *
 * @param[in]  data  data to be transferred (1..4095 bytes).
 * @param[in]  data_length  number of bytes to send.
 * @param[in]  baudrate  baudrate to be used for this communication [bps].
 * @param[in]  inter_frame  inter-frame time for segmented messages [us].
 * @param[in]  exit_fast  request an exit from fast protocol.
 * @param[in]  expect_response  expect a slave response.
 * @return  an error code representing the result of the operation.
 */
fast_err_t fast_ld_send_message(const uint8_t *data,
                                size_t data_length,
                                uint32_t baudrate,
                                uint32_t inter_frame,
                                bool exit_fast,
                                bool expect_response);

/** Receive a slave response message from the slave on the FAST bus
 *
 * @param[out]  data  data read in this session (to be freed by caller).
 * @param[out]  data_length  number of bytes read.
 * @param[in]   baudrate  baudrate to be used for this communication [bps].
 * @param[in]   inter_frame  inter-frame time for segmented messages [us].
 * @return  an error code representing the result of the operation.
 */
fast_err_t fast_ld_receive_message(uint8_t **data,
                                   size_t *data_length,
                                   uint32_t baudrate,
                                   uint32_t inter_frame);

#ifdef __cplusplus
}
#endif
