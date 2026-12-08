#include <freertos/FreeRTOS.h>

#include <freertos/task.h>
#include <driver/i2s.h>
#include <Arduino.h>


#define MIC_SCK_PIN 26
#define MIC_WS_PIN  25
#define MIC_SD_PIN  32

#define SPK_BCLK_PIN 27
#define SPK_LRC_PIN  33
#define SPK_DIN_PIN  22

#define SAMPLE_RATE       16000  
#define DMA_BUF_COUNT      8
#define DMA_BUF_LEN        256

#define DEFAULT_DELAY_MS  120     


#define RING_BUF_SAMPLES  8192
#define RING_BUF_MASK     (RING_BUF_SAMPLES - 1)

static int16_t ringBuf[RING_BUF_SAMPLES];
static volatile uint32_t writeHead = 0;

void setupI2S() {
    i2s_config_t mic_cfg = {
        .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
        .sample_rate = SAMPLE_RATE,
        .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
        .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
        .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
        .dma_buf_count = DMA_BUF_COUNT,
        .dma_buf_len = DMA_BUF_LEN,
        .use_apll = false,
        .tx_desc_auto_clear = false,
        .fixed_mclk = 0
    };

    i2s_pin_config_t mic_pins;
    mic_pins.mck_io_num   = I2S_PIN_NO_CHANGE;
    mic_pins.bck_io_num   = MIC_SCK_PIN;
    mic_pins.ws_io_num    = MIC_WS_PIN;
    mic_pins.data_out_num = I2S_PIN_NO_CHANGE;
    mic_pins.data_in_num  = MIC_SD_PIN;

    if (i2s_driver_install(I2S_NUM_1, &mic_cfg, 0, NULL) != ESP_OK) {
        Serial.println("ОШИБКА: Не удалось установить драйвер микрофона!");
    } else {
        i2s_set_pin(I2S_NUM_1, &mic_pins);
        Serial.println("Микрофон (INMP441) готов.");
    }


    i2s_config_t spk_cfg = mic_cfg;
    spk_cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
    spk_cfg.tx_desc_auto_clear = true; 

    i2s_pin_config_t spk_pins;
    spk_pins.mck_io_num   = I2S_PIN_NO_CHANGE;
    spk_pins.bck_io_num   = SPK_BCLK_PIN;
    spk_pins.ws_io_num    = SPK_LRC_PIN;
    spk_pins.data_out_num = SPK_DIN_PIN;
    spk_pins.data_in_num  = I2S_PIN_NO_CHANGE;

    if (i2s_driver_install(I2S_NUM_0, &spk_cfg, 0, NULL) != ESP_OK) {
        Serial.println("ОШИБКА: Не удалось установить драйвер динамика!");
    } else {
        i2s_set_pin(I2S_NUM_0, &spk_pins);
        Serial.println("Динамик (MAX98357A) готов.");
    }
}

static int16_t micTmpBuf[DMA_BUF_LEN];

void taskRecord(void* pv) {
    while (true) {
        size_t bytesRead = 0;
        i2s_read(I2S_NUM_1, micTmpBuf, sizeof(micTmpBuf), &bytesRead, portMAX_DELAY);
        uint32_t samplesRead = bytesRead / sizeof(int16_t);

        const int32_t GAIN = 8; 
        
        for (uint32_t i = 0; i < samplesRead; i++) {
            int32_t s = (int32_t)micTmpBuf[i] * GAIN;
            if      (s >  32767) s =  32767;
            else if (s < -32768) s = -32768;
            
            ringBuf[writeHead & RING_BUF_MASK] = (int16_t)s;
            writeHead++;
        }
    }
}

static int16_t spkTmpBuf[DMA_BUF_LEN];

void taskPlayback(void* pv) {
    uint32_t delaySamples = (uint32_t)SAMPLE_RATE * DEFAULT_DELAY_MS / 1000;
    while (writeHead < delaySamples) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    while (true) {
        uint32_t readPos = writeHead - delaySamples;

        for (uint32_t i = 0; i < DMA_BUF_LEN; i++) {
            spkTmpBuf[i] = ringBuf[(readPos + i) & RING_BUF_MASK];
        }

        size_t bytesWritten = 0;
        i2s_write(I2S_NUM_0, spkTmpBuf, sizeof(spkTmpBuf), &bytesWritten, portMAX_DELAY);
    }
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("\n=================================");
    Serial.println("  Запуск системы Fluenta DAF...  ");
    Serial.println("=================================");

    memset(ringBuf, 0, sizeof(ringBuf));
    setupI2S();

    xTaskCreatePinnedToCore(taskRecord, "RecordTask", 4096, NULL, 2, NULL, 1);
    xTaskCreatePinnedToCore(taskPlayback, "PlayTask", 4096, NULL, 2, NULL, 0);

    Serial.println("Система работает стабильно. Обработка звука запущена!");
}

void loop() {
    vTaskDelay(pdMS_TO_TICKS(2000));
    Serial.printf("[Статус] Сэмплов обработано: %u\n", writeHead);
}