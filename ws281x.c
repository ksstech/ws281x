// ws281x.c - Copyright (c) 2023-24 Andre M. Maree / KSS Technologies (Pty) Ltd.

#include "hal_platform.h"

#if (HAL_WS281X > 0)
#include "ws281x.h"

#include "hal_memory.h"
#include "syslog.h"
#include "systiming.h"
#include "report.h"

#include <string.h>
#include <stdint.h>

// ####################################### MACROS ##################################################

#define	debugFLAG					0xF000
#define	debugTIMING					(debugFLAG_GLOBAL & debugFLAG & 0x1000)
#define	debugTRACK					(debugFLAG_GLOBAL & debugFLAG & 0x2000)
#define	debugPARAM					(debugFLAG_GLOBAL & debugFLAG & 0x4000)
#define	debugRESULT					(debugFLAG_GLOBAL & debugFLAG & 0x8000)

// ###################################### Private variables ########################################

//static u8_t led_strip_pixels[3];
static rmt_led_strip_encoder_t * led_encoder = NULL;

// ###################################### Public variables #########################################

/**
 * @brief Simple helper function, converting HSV color space to RGB color space
 *
 * Wiki: https://en.wikipedia.org/wiki/HSL_and_HSV
 *
 */
void led_strip_hsv2rgb(u32_t h, u32_t s, u32_t v, u32_t *r, u32_t *g, u32_t *b) {
	h %= 360; // h -> [0,360]
    u32_t rgb_max = v * 2.55f;
    u32_t rgb_min = rgb_max * (100 - s) / 100.0f;

    u32_t i = h / 60;
    u32_t diff = h % 60;

    // RGB adjustment amount by hue
    u32_t rgb_adj = (rgb_max - rgb_min) * diff / 60;

    switch (i) {
    case 0:
        *r = rgb_max;
        *g = rgb_min + rgb_adj;
        *b = rgb_min;
        break;
    case 1:
        *r = rgb_max - rgb_adj;
        *g = rgb_max;
        *b = rgb_min;
        break;
    case 2:
        *r = rgb_min;
        *g = rgb_max;
        *b = rgb_min + rgb_adj;
        break;
    case 3:
        *r = rgb_min;
        *g = rgb_max - rgb_adj;
        *b = rgb_max;
        break;
    case 4:
        *r = rgb_min + rgb_adj;
        *g = rgb_min;
        *b = rgb_max;
        break;
    default:
        *r = rgb_max;
        *g = rgb_min;
        *b = rgb_max - rgb_adj;
        break;
    }
}

static size_t rmt_encode_led_strip(rmt_encoder_t *encoder, rmt_channel_handle_t channel, const void *primary_data, size_t data_size, rmt_encode_state_t *ret_state) {
    rmt_led_strip_encoder_t *led_encoder = __containerof(encoder, rmt_led_strip_encoder_t, base);
    rmt_encoder_handle_t bytes_encoder = led_encoder->bytes_encoder;
    rmt_encoder_handle_t copy_encoder = led_encoder->copy_encoder;
    rmt_encode_state_t session_state = RMT_ENCODING_RESET;
    rmt_encode_state_t state = RMT_ENCODING_RESET;
    size_t encoded_symbols = 0;
    switch (led_encoder->state) {
    case 0: // send RGB data
        encoded_symbols += bytes_encoder->encode(bytes_encoder, channel, primary_data, data_size, &session_state);
        if (session_state & RMT_ENCODING_COMPLETE) {
            led_encoder->state = 1; // switch to next state when current encoding session finished
        }
        if (session_state & RMT_ENCODING_MEM_FULL) {
            state |= RMT_ENCODING_MEM_FULL;
            goto out; // yield if there's no free space for encoding artifacts
        }
    // fall-through
    case 1: // send reset code
        encoded_symbols += copy_encoder->encode(copy_encoder, channel, &led_encoder->reset_code,
                                                sizeof(led_encoder->reset_code), &session_state);
        if (session_state & RMT_ENCODING_COMPLETE) {
            led_encoder->state = RMT_ENCODING_RESET; // back to the initial encoding session
            state |= RMT_ENCODING_COMPLETE;
        }
        if (session_state & RMT_ENCODING_MEM_FULL) {
            state |= RMT_ENCODING_MEM_FULL;
            goto out; // yield if there's no free space for encoding artifacts
        }
    }
out:
    *ret_state = state;
    return encoded_symbols;
}

static esp_err_t rmt_del_led_strip_encoder(rmt_encoder_t *encoder) {
    rmt_led_strip_encoder_t *led_encoder = __containerof(encoder, rmt_led_strip_encoder_t, base);
    rmt_del_encoder(led_encoder->bytes_encoder);
    rmt_del_encoder(led_encoder->copy_encoder);
    free(led_encoder);
    return ESP_OK;
}

static esp_err_t rmt_led_strip_encoder_reset(rmt_encoder_t *encoder) {
    rmt_led_strip_encoder_t *led_encoder = __containerof(encoder, rmt_led_strip_encoder_t, base);
    rmt_encoder_reset(led_encoder->bytes_encoder);
    rmt_encoder_reset(led_encoder->copy_encoder);
    led_encoder->state = RMT_ENCODING_RESET;
    return ESP_OK;
}

esp_err_t rmt_new_led_strip_encoder(const led_strip_encoder_config_t *config, rmt_encoder_handle_t *ret_encoder) {
    esp_err_t ret = ESP_OK;
    if (config == NULL || ret_encoder == NULL) {
        ret = ESP_ERR_INVALID_ARG;
        goto err;
    }
    led_encoder = rmt_alloc_encoder_mem(sizeof(rmt_led_strip_encoder_t));
    if (led_encoder == NULL) {
        ret = ESP_ERR_NO_MEM;
        goto err;
    }
    led_encoder->base.encode = rmt_encode_led_strip;
    led_encoder->base.del = rmt_del_led_strip_encoder;
    led_encoder->base.reset = rmt_led_strip_encoder_reset;
    // different led strip might have its own timing requirements, following parameter is for WS2812
    rmt_bytes_encoder_config_t bytes_encoder_config = {
        .bit0 = {
            .level0 = 1,
            .duration0 = 0.3 * config->resolution / 1000000, // T0H=0.3us
            .level1 = 0,
            .duration1 = 0.9 * config->resolution / 1000000, // T0L=0.9us
        },
        .bit1 = {
            .level0 = 1,
            .duration0 = 0.9 * config->resolution / 1000000, // T1H=0.9us
            .level1 = 0,
            .duration1 = 0.3 * config->resolution / 1000000, // T1L=0.3us
        },
        .flags.msb_first = 1 // WS2812 transfer bit order: G7...G0R7...R0B7...B0
    };
    if ((ret = rmt_new_bytes_encoder(&bytes_encoder_config, &led_encoder->bytes_encoder)) != ESP_OK)
        goto err;
    rmt_copy_encoder_config_t copy_encoder_config = {};
    if ((ret = rmt_new_copy_encoder(&copy_encoder_config, &led_encoder->copy_encoder)) != ESP_OK)
        goto err;

    uint32_t reset_ticks = config->resolution / 1000000 * 50 / 2; // reset code duration defaults to 50us
    led_encoder->reset_code = (rmt_symbol_word_t) {
        .level0 = 0,
        .duration0 = reset_ticks,
        .level1 = 0,
        .duration1 = reset_ticks,
    };
    *ret_encoder = &led_encoder->base;
    return ESP_OK;
err:
    ws281XDeInit();
    xSyslogError(__FUNCTION__, ret);
    return ret;
}

void ws281xInit(rmt_channel_handle_t * pRmtChHndl, rmt_encoder_handle_t * pRmtEncHandle, rmt_tx_channel_config_t * pRmtChCfg) {
    ESP_ERROR_CHECK(rmt_new_tx_channel(pRmtChCfg, pRmtChHndl));
    led_strip_encoder_config_t encoder_config = { .resolution = RMT_LED_STRIP_RESOLUTION_HZ, };
    ESP_ERROR_CHECK(rmt_new_led_strip_encoder(&encoder_config, pRmtEncHandle));
    ESP_ERROR_CHECK(rmt_enable(*pRmtChHndl));
}

void ws281XDeInit(void) {
    if (led_encoder) {
        if (led_encoder->bytes_encoder)
            rmt_del_encoder(led_encoder->bytes_encoder);
        if (led_encoder->copy_encoder)
            rmt_del_encoder(led_encoder->copy_encoder);
        free(led_encoder);
    }
}

void ws281xTest(int pin) {
    halMemorySystemReport(NULL);
	static u8_t rgbBuf[idxNUM];
	static rmt_transmit_config_t tx_config = { .loop_count = 0, }; // no transfer loop
	static rmt_channel_handle_t chan_hndl = NULL;
	static rmt_encoder_handle_t enc_hndl = NULL;
	if (chan_hndl == NULL && enc_hndl == NULL) {
	    static rmt_tx_channel_config_t tx_chan_config = {
    	    .clk_src = RMT_CLK_SRC_DEFAULT, // select source clock
    	    .mem_block_symbols = 64, // increase the block size can make the LED less flickering
    	    .resolution_hz = RMT_LED_STRIP_RESOLUTION_HZ,
    	    .trans_queue_depth = 4, // set the number of transactions that can be pending in the background
	    };
		tx_chan_config.gpio_num = pin;
	    ws281xInit(&chan_hndl, &enc_hndl, &tx_chan_config);
	}
    IF_SYSTIMER_INIT(debugTIMING, stWS281X, stMICROS, "ws281X", 1, 100);
    for(u8_t rgbVal = 1; rgbVal > 0; rgbVal += 1) {
	    rgbBuf[idxRED] = rgbBuf[idxGREEN] = rgbBuf[idxBLUE] = rgbVal;
        IF_SYSTIMER_START(debugTIMING, stWS281X);
	    ESP_ERROR_CHECK(rmt_transmit(chan_hndl, enc_hndl, rgbBuf, sizeof(rgbBuf), &tx_config));
        IF_SYSTIMER_STOP(debugTIMING, stWS281X);
        vTaskDelay(100);
    }
    rgbBuf[idxRED] = rgbBuf[idxGREEN] = rgbBuf[idxBLUE] = 0;
    ESP_ERROR_CHECK(rmt_transmit(chan_hndl, enc_hndl, rgbBuf, sizeof(rgbBuf), &tx_config));
    rmt_tx_wait_all_done(chan_hndl, 5000);
    ws281XDeInit();
    halMemorySystemReport(NULL);
}

#endif
