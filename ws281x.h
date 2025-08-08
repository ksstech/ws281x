// ws281x.h

/*  |---3--| |---2--| |---1--| |---0--|
    | White| | Blue | | Green| |  Red |
    3      2 2      1 1      0 0      0
    1      4 3      6 5      8 7      0

    Each LED (R/G/B/W) uses an 8-bit value to select the intensity/brightness
    Each 8-bit LED value translates into 8x 32-bit values, 16-bit 1/on time, 16-bit 0/off time
    Each 16-bit on/off time is formatted as 15-bit duration and 1-bit on/off

    https://www.espboards.dev/blog/addressable-led-strips-esp32/
*/

#pragma once

#include <stdint.h>
#include "definitions.h"

#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"

#ifdef __cplusplus
extern "C" {
#endif

// ########################################### Macros ##############################################

#define RMT_LED_STRIP_RESOLUTION_HZ 10000000 // 10MHz resolution, 1 tick = 0.1us (led strip needs a high resolution)

// ######################################## Enumerations ###########################################

enum { idxRED, idxGREEN, idxBLUE, idxNUM };

// ######################################### Structures ############################################

typedef struct {
    rmt_encoder_t base;
    rmt_encoder_t *bytes_encoder;
    rmt_encoder_t *copy_encoder;
    int state;
    rmt_symbol_word_t reset_code;
} rmt_led_strip_encoder_t;

/**
 * @brief Type of led strip encoder configuration
 */
typedef struct {
    uint32_t resolution; /*!< Encoder resolution, in Hz */
} led_strip_encoder_config_t;

// ######################################### Public APIs ###########################################

/**
 * @brief Create RMT encoder for encoding LED strip pixels into RMT symbols
 * @param[in] config Encoder configuration
 * @param[out] ret_encoder Returned encoder handle
 * @return
 *      - ESP_ERR_INVALID_ARG for any invalid arguments
 *      - ESP_ERR_NO_MEM out of memory when creating led strip encoder
 *      - ESP_OK if creating encoder successfully
 */
esp_err_t rmt_new_led_strip_encoder(const led_strip_encoder_config_t *config, rmt_encoder_handle_t *ret_encoder);

/**
 * @brief
 * @param
 * @return
 */
void ws281xInit(rmt_channel_handle_t * pRmtChHndl, rmt_encoder_handle_t * pRmtEncHandle, rmt_tx_channel_config_t * pRmtChCfg);

/**
 * @brief
 * @param
 * @return
 */
void ws281XDeInit(void);

#ifdef __cplusplus
}
#endif

