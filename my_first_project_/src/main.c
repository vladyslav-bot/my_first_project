#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/i2s_std.h"
#include "led_strip.h"
#include "esp_log.h"

static const char *TAG = "AUDIO_SYSTEM";

// --- КОНФІГУРАЦІЯ ПІНІВ ---
#define BCLK_PIN 5
#define WS_PIN   6
#define DIN0_PIN 7  // Mic 1 & 2
#define DIN1_PIN 11 // Mic 3 & 4
#define LED_PIN  12
#define LED_COUNT 12

// Стан системи (п. 1.3 чек-листа)
typedef enum { STATE_CALIBRATING, STATE_RUNNING } sys_mode_t;
static sys_mode_t current_mode = STATE_CALIBRATING;

static QueueHandle_t data_queue = NULL; // п. 3.2
static i2s_chan_handle_t rx0 = NULL, rx1 = NULL;
static led_strip_handle_t led_ring;

// --- ІНІЦІАЛІЗАЦІЯ ЗАЛІЗА ---
void init_hardware() {
    // 1. Світлодіоди (Виправлена ініціалізація п. 4.1)
    led_strip_config_t strip_cfg = {
        .strip_gpio_num = LED_PIN,
        .max_leds = LED_COUNT,
        .led_pixel_format = LED_PIXEL_FORMAT_GRB,
        .led_model = LED_MODEL_WS2812,
    };
    led_strip_rmt_config_t rmt_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000, // 10MHz
    };
    ESP_ERROR_CHECK(led_strip_new_rmt_device(&strip_cfg, &rmt_cfg, &led_ring));

    // 2. I2S DMA (п. 6.2)
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, NULL, &rx0));
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, NULL, &rx1));

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(16000),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {.mclk = -1, .bclk = BCLK_PIN, .ws = WS_PIN, .dout = -1, .din = DIN0_PIN}
    };
    
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx0, &std_cfg));
    std_cfg.gpio_cfg.din = DIN1_PIN; // Друга лінія даних
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx1, &std_cfg));

    ESP_ERROR_CHECK(i2s_channel_enable(rx0));
    ESP_ERROR_CHECK(i2s_channel_enable(rx1));
}

// --- ЗАДАЧА 1: ОБРОБКА ЗВУКУ (Ядро 1) ---
void audio_task(void *pv) {
    int32_t b0[2], b1[2]; size_t read_bytes;
    float offsets[4] = {0}, noise[4] = {0};
    int cal_cnt = 0;

    while(1) {
        if(i2s_channel_read(rx0, b0, sizeof(b0), &read_bytes, 100) == ESP_OK &&
           i2s_channel_read(rx1, b1, sizeof(b1), &read_bytes, 100) == ESP_OK) {
            
            float raw[4] = {(float)(b0[0]>>12), (float)(b0[1]>>12), (float)(b1[0]>>12), (float)(b1[1]>>12)};

            if(current_mode == STATE_CALIBRATING) {
                for(int i=0; i<4; i++) {
                    offsets[i] = (0.05 * raw[i]) + (0.95 * offsets[i]);
                    float d = fabsf(raw[i] - offsets[i]);
                    if(d > noise[i]) noise[i] = d;
                }
                if(++cal_cnt > 200) {
                    current_mode = STATE_RUNNING;
                    ESP_LOGI(TAG, "Калібрування завершено.");
                }
            } else {
                int winner = -1; float max_amp = 0;
                for(int i=0; i<4; i++) {
                    if (noise[i] > 300000) continue; // Ігноруємо "битих" (п. 5.3)

                    offsets[i] = (0.01 * raw[i]) + (0.99 * offsets[i]);
                    float amp = fabsf(raw[i] - offsets[i]) - (noise[i] * 1.8);
                    
                    if (i != 1) amp *= 1.4; // Корекція чутливості

                    if(amp > max_amp && amp > 8000) { // п. 4.4 Boundary conditions
                        max_amp = amp; winner = i;
                    }
                }
                xQueueOverwrite(data_queue, &winner); // Асинхронна передача п. 2.4
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10)); // п. 5.1 WDT
    }
}

// --- ЗАДАЧА 2: ВІЗУАЛІЗАЦІЯ (Ядро 0) ---
void led_task(void *pv) {
    int mic_idx;
    int map[4][3] = {{11,0,1}, {5,6,7}, {8,9,10}, {2,3,4}};
    uint8_t rgb[4][3] = {{0,255,0}, {255,0,0}, {0,0,255}, {255,255,0}};

    while(1) {
        if(xQueueReceive(data_queue, &mic_idx, portMAX_DELAY)) {
            led_strip_clear(led_ring);
            if(mic_idx != -1) {
                printf("Active Mic: %d\n", mic_idx + 1);
                for(int i=0; i<3; i++) 
                    led_strip_set_pixel(led_ring, map[mic_idx][i], rgb[mic_idx][0], rgb[mic_idx][1], rgb[mic_idx][2]);
            }
            led_strip_refresh(led_ring);
        }
    }
}

void app_main(void) {
    init_hardware();
    data_queue = xQueueCreate(1, sizeof(int));
    
    // Розподіл задач по ядрах (п. 1.1, 6.4)
    xTaskCreatePinnedToCore(audio_task, "audio_job", 4096, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(led_task, "led_job", 4096, NULL, 4, NULL, 0);
}