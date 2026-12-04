/**
 * @file
 * @brief FAST error code definitions.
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
 * @details Definitions of the FAST error codes.
 * @{
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/** FAST error code enum */
typedef enum fast_err_e {
    FAST_OK = 0,                                /**< operation was successful */
    FAST_FAIL_UNKNOWN = -1,                     /**< unknown error */
    FAST_FAIL_INTERNAL = -2,                    /**< internal error */
    FAST_FAIL_TX_COLLISION = -16,               /**< collision was detected */
    FAST_FAIL_RX_STOPBIT = -17,                 /**< stopbit error was detected */
    FAST_FAIL_RX_TIMEOUT = -18,                 /**< timeout occurred during receiving */
    FAST_FAIL_CHECKSUM = -19,                   /**< checksum error was detected */
    FAST_FAIL_TX_BUS_DRV_ERROR = -20,           /**< bus did not change to low level */
    FAST_FAIL_INVALID_RESP_ID = -21,            /**< incorrect response frame id was received */
    FAST_FAIL_SERVER_ERR = -22,                 /**< internal server error occurred during handling */
    FAST_FAIL_TL_NOT_EXPECTED = -32,            /**< tl error: an unexpected response was received */
    FAST_FAIL_TL_INV_NAD = -33,                 /**< tl error: an invalid nad was received */
    FAST_FAIL_TL_INV_PCI = -34,                 /**< tl error: an invalid pci was received */
    FAST_FAIL_TL_INV_FRAMECOUNTER = -35,        /**< tl error: an invalid frame counter was received */
    FAST_FAIL_TL_INV_DATALEN = -36,             /**< tl error: invalid data length */
    FAST_FAIL_MAX = -64                         /**< reserved: maximum range marker */
} fast_err_t;                                   /**< FAST error code type */

/** convert a FAST error code into a human readable message
 *
 * @param[in]  code  FAST error code to translate.
 * @returns  A constant string describing the error.
 *           Returns "Unknown error" if the code is unrecognized.
 */
const char *fast_err_to_string(fast_err_t code);

/** @} */

#ifdef __cplusplus
}
#endif
