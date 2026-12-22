/**
 * @file
 * @brief FAST error code module.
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
 * @details Implementations of the FAST error code module.
 */
#include <stddef.h>

#include "fast_err.h"

#define ARRAY_SIZE(arr) (sizeof(arr) / sizeof((arr)[0]))

static const struct {
    fast_err_t code;
    const char *name;
} fast_error_codes_dict[] = {
    {FAST_OK, "operation was successful"},
    {FAST_FAIL_UNKNOWN, "unknown error"},
    {FAST_FAIL_INTERNAL, "internal error"},
    {FAST_FAIL_TX_COLLISION, "collision was detected"},
    {FAST_FAIL_RX_STOPBIT, "stopbit error was detected"},
    {FAST_FAIL_RX_TIMEOUT, "timeout occurred during receiving"},
    {FAST_FAIL_CHECKSUM, "checksum error was detected"},
    {FAST_FAIL_TX_BUS_DRV_ERROR, "bus did not change to low level"},
    {FAST_FAIL_INVALID_RESP_ID, "incorrect response frame id was received"},
    {FAST_FAIL_SERVER_ERR, "internal server error occurred during handling"},
    {FAST_FAIL_TL_NOT_EXPECTED, "Transport Layer error: an unexpected response was received"},
    {FAST_FAIL_TL_INV_NAD, "Transport Layer error: an invalid nad was received"},
    {FAST_FAIL_TL_INV_PCI, "Transport Layer error: an invalid pci was received"},
    {FAST_FAIL_TL_INV_FRAMECOUNTER, "Transport Layer error: an invalid frame counter was received"},
    {FAST_FAIL_TL_INV_DATALEN, "Transport Layer error: invalid data length"},
};

const char *fast_err_to_string(fast_err_t code) {
    for (size_t i = 0; i < ARRAY_SIZE(fast_error_codes_dict); ++i) {
        if (fast_error_codes_dict[i].code == code) {
            return fast_error_codes_dict[i].name;
        }
    }

    return "Unknown error";
}
