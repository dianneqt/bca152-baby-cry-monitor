#pragma once

#include <cstring>
#include <mutex>
#include <functional>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2s_std.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "sdkconfig.h"

#include "edge-impulse-sdk/classifier/ei_run_classifier.h"

namespace app
{
class AppAudio
{
private:
    static constexpr const char *TAG{"app-audio"};

    // INMP441 wiring (change here only)
    static constexpr gpio_num_t PIN_BCLK{GPIO_NUM_4}; // INMP441 SCK
    static constexpr gpio_num_t PIN_WS{GPIO_NUM_5};   // INMP441 WS
    static constexpr gpio_num_t PIN_DIN{GPIO_NUM_6};  // INMP441 SD

    static constexpr int SAMPLE_RATE{16000};
    static constexpr int CRYING_IDX{0};
    static constexpr int NOISE_IDX{1};

    static constexpr int AUDIO_BUFFER_SIZE{16000};
    static constexpr int CHUNK_SAMPLES{512};

    float *m_audio_buffer;
    float *m_features;
    int m_audio_buffer_ptr{0};
    std::mutex m_features_mutex;

    // Action task: stack in external RAM (PDF: saves internal heap)
    static constexpr int ACTION_TASK_BUFF_SIZE{16 * 1024};
    inline static uint8_t *m_action_task_buffer;
    inline static StaticTask_t m_action_task_data;

    // Feed task: stack in internal RAM (PDF: must not be external)
    static constexpr int FEED_TASK_BUFF_SIZE{8 * 1024};
    inline static uint8_t m_feed_task_buffer[FEED_TASK_BUFF_SIZE];
    inline static StaticTask_t m_feed_task_data;

    i2s_chan_handle_t m_rx_handle{nullptr};

    std::function<void(bool)> m_crying_fn;
    bool m_crying;

    static void feedTask(void *arg)
    {
        AppAudio *obj{static_cast<AppAudio *>(arg)};
        int32_t raw[CHUNK_SAMPLES];

        while (true)
        {
            size_t bytes_read = 0;
            if (i2s_channel_read(obj->m_rx_handle, raw, sizeof(raw),
                                 &bytes_read, portMAX_DELAY) != ESP_OK)
            {
                continue;
            }
            int n = bytes_read / sizeof(int32_t);

            std::lock_guard<std::mutex> guard(obj->m_features_mutex);
            for (int i = 0; i < n; ++i)
            {
                // INMP441: 24-bit data left-aligned in a 32-bit slot
                int32_t s = raw[i] >> 14;
                if (s > 32767) s = 32767;
                if (s < -32768) s = -32768;

                obj->m_audio_buffer_ptr %= AUDIO_BUFFER_SIZE;
                obj->m_audio_buffer[obj->m_audio_buffer_ptr++] = (float)s;
            }
        }
    }

    static void actionTask(void *arg)
    {
        AppAudio *obj{static_cast<AppAudio *>(arg)};
        ei_impulse_result_t result = {nullptr};

        auto get_data_fn = [&obj](size_t offset, size_t length,
                                  float *out_ptr) -> int
        {
            memcpy(out_ptr, obj->m_features + offset, length * sizeof(float));
            return 0;
        };

        while (true)
        {
            signal_t features_signal{get_data_fn, AUDIO_BUFFER_SIZE};
            int result_idx{NOISE_IDX};

            {
                std::lock_guard<std::mutex> guard(obj->m_features_mutex);

                // flatten the circular buffer into time order (oldest first)
                for (int i = 0; i < AUDIO_BUFFER_SIZE; ++i)
                {
                    obj->m_features[i] = obj->m_audio_buffer[
                        (obj->m_audio_buffer_ptr + i) % AUDIO_BUFFER_SIZE];
                }

                if (run_classifier(&features_signal, &result) == EI_IMPULSE_OK)
                {
                    for (uint16_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; ++i)
                    {
                        if (result.classification[i].value >
                            result.classification[result_idx].value)
                        {
                            result_idx = i;
                        }
                    }
                }
            }

            switch (result_idx)
            {
            case CRYING_IDX:
            {
                if (!obj->m_crying)
                {
                    obj->m_crying_fn(true);
                    obj->m_crying = true;
                }
            }
            break;
            case NOISE_IDX:
            {
                if (obj->m_crying)
                {
                    obj->m_crying_fn(false);
                    obj->m_crying = false;
                }
            }
            break;
            default:
                break;
            }

            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

public:
    void init(std::function<void(bool)> f)
    {
        m_crying_fn = f;
        m_crying = false;

        // > 1024 bytes goes to PSRAM (sdkconfig threshold, PDF Figure 12.15)
        m_audio_buffer = new float[AUDIO_BUFFER_SIZE];
        m_features = new float[AUDIO_BUFFER_SIZE];
        memset(m_audio_buffer, 0, AUDIO_BUFFER_SIZE * sizeof(float));
        m_action_task_buffer = new uint8_t[ACTION_TASK_BUFF_SIZE];

        // I2S receiver for the INMP441 (replaces esp_board_init and the AFE)
        i2s_chan_config_t chan_cfg =
            I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
        ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, nullptr, &m_rx_handle));

        i2s_std_config_t std_cfg = {
            .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
            .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
                I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO),
            .gpio_cfg = {
                .mclk = I2S_GPIO_UNUSED,
                .bclk = PIN_BCLK,
                .ws = PIN_WS,
                .dout = I2S_GPIO_UNUSED,
                .din = PIN_DIN,
                .invert_flags = {false, false, false},
            },
        };
        std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT; // L/R pin tied to GND

        ESP_ERROR_CHECK(i2s_channel_init_std_mode(m_rx_handle, &std_cfg));
        ESP_ERROR_CHECK(i2s_channel_enable(m_rx_handle));
        ESP_LOGI(TAG, "I2S microphone ready");
    }

    void start(void)
    {
        // feed task on CPU-0, action task on CPU-1 (as in the PDF)
        xTaskCreateStaticPinnedToCore(feedTask, "feed", FEED_TASK_BUFF_SIZE,
                                      this, 5, m_feed_task_buffer,
                                      &m_feed_task_data, 0);
        xTaskCreateStaticPinnedToCore(actionTask, "action",
                                      ACTION_TASK_BUFF_SIZE, this, 5,
                                      m_action_task_buffer,
                                      &m_action_task_data, 1);
    }
};
} // namespace app