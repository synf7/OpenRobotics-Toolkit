#include <inttypes.h>
#include <stdio.h>

#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PCNT_LIMIT 30000
#define PCNT_GLITCH_NS 1000

// Example wiring for an ESP32-S3 DevKitC-1-style board.
// Left encoder: A=GPIO4, B=GPIO5. Right encoder: A=GPIO6, B=GPIO7.
// Confirm these pins are exposed and unused on your exact board revision.
typedef struct {
    pcnt_unit_handle_t unit;
    pcnt_channel_handle_t channel_a;
    pcnt_channel_handle_t channel_b;
} ort_esp32s3_encoder_t;

static void encoder_init(ort_esp32s3_encoder_t *encoder,
                         gpio_num_t pin_a,
                         gpio_num_t pin_b)
{
    const pcnt_unit_config_t unit_config = {
        .high_limit = PCNT_LIMIT,
        .low_limit = -PCNT_LIMIT,
        .accum_count = 1,
    };
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &encoder->unit));

    const pcnt_chan_config_t channel_a_config = {
        .edge_gpio_num = pin_a,
        .level_gpio_num = pin_b,
    };
    ESP_ERROR_CHECK(pcnt_new_channel(encoder->unit, &channel_a_config,
                                     &encoder->channel_a));

    const pcnt_chan_config_t channel_b_config = {
        .edge_gpio_num = pin_b,
        .level_gpio_num = pin_a,
    };
    ESP_ERROR_CHECK(pcnt_new_channel(encoder->unit, &channel_b_config,
                                     &encoder->channel_b));

    // Decode both edges of both quadrature phases (x4).
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(
        encoder->channel_a,
        PCNT_CHANNEL_EDGE_ACTION_INCREASE,
        PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(
        encoder->channel_a,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP,
        PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(
        encoder->channel_b,
        PCNT_CHANNEL_EDGE_ACTION_DECREASE,
        PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(
        encoder->channel_b,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP,
        PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    // Accumulate across hardware counter limit crossings. The driver requires
    // both limits to be registered as watch points for overflow compensation.
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(encoder->unit, PCNT_LIMIT));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(encoder->unit, -PCNT_LIMIT));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(encoder->unit));

    const pcnt_glitch_filter_config_t filter_config = {
        .max_glitch_ns = PCNT_GLITCH_NS,
    };
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(encoder->unit, &filter_config));
    ESP_ERROR_CHECK(pcnt_unit_enable(encoder->unit));
    ESP_ERROR_CHECK(pcnt_unit_start(encoder->unit));
}

static int64_t encoder_read(const ort_esp32s3_encoder_t *encoder)
{
    int count = 0;
    ESP_ERROR_CHECK(pcnt_unit_get_count(encoder->unit, &count));
    return (int64_t)count;
}

void app_main(void)
{
    ort_esp32s3_encoder_t left = {0};
    ort_esp32s3_encoder_t right = {0};

    encoder_init(&left, GPIO_NUM_4, GPIO_NUM_5);
    encoder_init(&right, GPIO_NUM_6, GPIO_NUM_7);

    while (1) {
        const int64_t left_ticks = encoder_read(&left);
        const int64_t right_ticks = encoder_read(&right);

        printf("left=%" PRId64 " right=%" PRId64 "\n",
               left_ticks, right_ticks);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
