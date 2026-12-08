// Fluenta v2 — DAF + FAF, регулировка задержки потенциометром.
// СТАТУС: в разработке, ещё не проверена на устройстве.
// Рабочая прошивка прототипа — Fluenta/Fluenta.ino (DAF, 120 мс).
//
// Отличия от v1:
//  - задержка 50–150 мс задаётся потенциометром (плавно, без щелчков);
//  - кнопка переключает режим: DAF  <->  DAF + FAF (сдвиг тона вниз на полоктавы);
//  - отдельный счётчик воспроизведения вместо пересчёта от writeHead каждый блок
//    (меньше разрывов звука на стыке DMA-блоков).

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <driver/i2s.h>
#include <Arduino.h>
#include <math.h>

// ---------- Пины ----------
#define MIC_SCK_PIN 26
#define MIC_WS_PIN  25
#define MIC_SD_PIN  32

#define SPK_BCLK_PIN 27
#define SPK_LRC_PIN  33
#define SPK_DIN_PIN  22

#define POT_PIN       34   // потенциометр: крайние выводы на 3.3V и GND, средний на GPIO34 (ADC1)
#define MODE_BTN_PIN  4    // кнопка между GPIO4 и GND (внутренняя подтяжка к 3.3V)

// ---------- Звук ----------
#define SAMPLE_RATE    16000
#define DMA_BUF_COUNT  8
#define DMA_BUF_LEN    256
#define MIC_GAIN       8

#define RING_BUF_SAMPLES 8192                 // ~512 мс при 16 кГц
#define RING_BUF_MASK    (RING_BUF_SAMPLES - 1)

// ---------- Задержка ----------
#define DELAY_MIN_MS      50
#define DELAY_MAX_MS      150
#define DEFAULT_DELAY_MS  120   // если потенциометр не подключён (USE_POT 0)
#define USE_POT           1
// Насколько быстро задержка догоняет потенциометр: сэмплов задержки за сэмпл звука.
// 0.05 → переход 50→150 мс примерно за 2 с, без щелчков.
#define DELAY_SLEW        0.05f

// ---------- FAF ----------
#define FAF_SEMITONES  (-6.0f)  // сдвиг тона: −6 полутонов = вниз на полоктавы
#define FAF_WINDOW     512      // окно сдвига тона, сэмплов (32 мс); добавляет в среднем ~16 мс задержки

static_assert((RING_BUF_SAMPLES & RING_BUF_MASK) == 0, "RING_BUF_SAMPLES must be a power of 2");
static_assert((uint32_t)SAMPLE_RATE * DELAY_MAX_MS / 1000 + FAF_WINDOW + 2 * DMA_BUF_LEN < RING_BUF_SAMPLES,
              "Ring buffer too small for max delay + FAF window");
static_assert((uint32_t)SAMPLE_RATE * DELAY_MIN_MS / 1000 > 2 * DMA_BUF_LEN,
              "Min delay must exceed playback block size");

static int16_t ringBuf[RING_BUF_SAMPLES];
static volatile uint32_t writeHead = 0;

static volatile float targetDelaySamples = (float)SAMPLE_RATE * DEFAULT_DELAY_MS / 1000.0f;
static volatile bool  fafEnabled = false;

static inline float msToSamples(float ms) { return ms * SAMPLE_RATE / 1000.0f; }

// ---------- I2S ----------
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

// ---------- Запись ----------
static int16_t micTmpBuf[DMA_BUF_LEN];

void taskRecord(void* pv) {
    while (true) {
        size_t bytesRead = 0;
        i2s_read(I2S_NUM_1, micTmpBuf, sizeof(micTmpBuf), &bytesRead, portMAX_DELAY);
        uint32_t samplesRead = bytesRead / sizeof(int16_t);

        uint32_t wh = writeHead;
        for (uint32_t i = 0; i < samplesRead; i++) {
            int32_t s = (int32_t)micTmpBuf[i] * MIC_GAIN;
            if      (s >  32767) s =  32767;
            else if (s < -32768) s = -32768;
            ringBuf[wh & RING_BUF_MASK] = (int16_t)s;
            wh++;
        }
        writeHead = wh;   // публикуем позицию только после записи всего блока
    }
}

// ---------- Воспроизведение ----------
// Сэмпл, записанный `delay` сэмплов назад относительно позиции `now` (дробная задержка,
// линейная интерполяция между соседними сэмплами).
static inline float tapAt(uint32_t now, float delay) {
    uint32_t di = (uint32_t)delay;
    float f = delay - (float)di;
    uint32_t n0 = now - di;
    float a = ringBuf[n0 & RING_BUF_MASK];
    float b = ringBuf[(n0 - 1) & RING_BUF_MASK];
    return a + (b - a) * f;
}

static int16_t spkTmpBuf[DMA_BUF_LEN];

void taskPlayback(void* pv) {
    // Ждём, пока в буфере накопится запас на максимальную задержку + окно FAF.
    const uint32_t warmup = (uint32_t)msToSamples(DELAY_MAX_MS) + FAF_WINDOW + DMA_BUF_LEN;
    while (writeHead < warmup) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    const float fafRatio = powf(2.0f, FAF_SEMITONES / 12.0f);  // 0.707 для −6 полутонов
    const float fafStep  = 1.0f - fafRatio;                     // прирост задержки за сэмпл
    const float W        = (float)FAF_WINDOW;

    float    curDelay = targetDelaySamples;
    float    fafPhase = 0.0f;           // 0..W
    uint32_t playHead = writeHead;      // собственный счётчик воспроизведения

    while (true) {
        // Если счётчики разошлись (сбой, долгая блокировка), синхронизируемся заново.
        int32_t drift = (int32_t)(writeHead - playHead);
        if (drift < 0 || drift > 4 * DMA_BUF_LEN) {
            playHead = writeHead;
        }

        const float tgt = targetDelaySamples;
        const bool  faf = fafEnabled;

        for (uint32_t i = 0; i < DMA_BUF_LEN; i++) {
            // Плавно ведём задержку к значению потенциометра.
            float d = tgt - curDelay;
            if      (d >  DELAY_SLEW) d =  DELAY_SLEW;
            else if (d < -DELAY_SLEW) d = -DELAY_SLEW;
            curDelay += d;

            uint32_t now = playHead + i;
            float out;

            if (!faf) {
                out = tapAt(now, curDelay);
            } else {
                // Сдвиг тона на линии задержки: два отвода, сдвинутые на пол-окна,
                // с треугольным перекрёстным затуханием (сумма весов = 1).
                fafPhase += fafStep;
                if (fafPhase >= W) fafPhase -= W;
                float p2 = fafPhase + W * 0.5f;
                if (p2 >= W) p2 -= W;
                float g1 = 1.0f - fabsf(2.0f * fafPhase / W - 1.0f);
                float g2 = 1.0f - g1;
                out = g1 * tapAt(now, curDelay + fafPhase)
                    + g2 * tapAt(now, curDelay + p2);
            }

            int32_t s = (int32_t)lrintf(out);
            if      (s >  32767) s =  32767;
            else if (s < -32768) s = -32768;
            spkTmpBuf[i] = (int16_t)s;
        }
        playHead += DMA_BUF_LEN;

        size_t bytesWritten = 0;
        i2s_write(I2S_NUM_0, spkTmpBuf, sizeof(spkTmpBuf), &bytesWritten, portMAX_DELAY);
    }
}

// ---------- Потенциометр и кнопка ----------
void taskControl(void* pv) {
    float potMs = DEFAULT_DELAY_MS;
    bool  lastStable = HIGH, lastRead = HIGH;
    uint8_t stableCount = 0;

    while (true) {
#if USE_POT
        int raw = analogRead(POT_PIN);                       // 0..4095
        float ms = DELAY_MIN_MS + (DELAY_MAX_MS - DELAY_MIN_MS) * (raw / 4095.0f);
        potMs += 0.2f * (ms - potMs);                        // сглаживание шума АЦП
        targetDelaySamples = msToSamples(potMs);
#endif

        // Кнопка: переключение по нажатию, антидребезг ~60 мс.
        bool r = digitalRead(MODE_BTN_PIN);
        if (r == lastRead) {
            if (stableCount < 3) stableCount++;
        } else {
            stableCount = 0;
            lastRead = r;
        }
        if (stableCount == 3 && r != lastStable) {
            lastStable = r;
            if (r == LOW) {
                fafEnabled = !fafEnabled;
                Serial.printf("[Режим] %s\n", fafEnabled ? "DAF + FAF" : "DAF");
            }
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("\n=================================");
    Serial.println("  Запуск системы Fluenta v2...   ");
    Serial.println("=================================");

    pinMode(MODE_BTN_PIN, INPUT_PULLUP);
    analogReadResolution(12);
    analogSetPinAttenuation(POT_PIN, ADC_11db);   // полный диапазон 0–3.3 В

    memset(ringBuf, 0, sizeof(ringBuf));
    setupI2S();

    xTaskCreatePinnedToCore(taskRecord,   "RecordTask",  4096, NULL, 3, NULL, 1);
    xTaskCreatePinnedToCore(taskControl,  "ControlTask", 3072, NULL, 1, NULL, 1);
    xTaskCreatePinnedToCore(taskPlayback, "PlayTask",    4096, NULL, 3, NULL, 0);

    Serial.println("Обработка звука запущена.");
}

void loop() {
    vTaskDelay(pdMS_TO_TICKS(2000));
    Serial.printf("[Статус] Задержка: %.0f мс | Режим: %s | Сэмплов: %u\n",
                  targetDelaySamples * 1000.0f / SAMPLE_RATE,
                  fafEnabled ? "DAF + FAF" : "DAF",
                  (unsigned)writeHead);
}
