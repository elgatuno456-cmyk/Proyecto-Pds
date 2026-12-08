/*
  PDS - Etapa 2: FFT y analisis de señales en tiempo real sobre ESP32-S3.
  Hardware (heredado de Etapa 1):
    - ESP32-S3
    - Microfono INMP441 (I2S RX, 24 bits utiles en slot de 32 bits)
    - Amplificador + DAC MAX98357A (I2S TX)
    - ADS1115 + Potenciometro (I2C)
  Arduino-ESP32 3.x (incluye driver/i2s_std.h y espressif__esp-dsp).
*/

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "driver/i2s_std.h"
#include "esp_err.h"
#include "esp_timer.h"

#include "EchoDSP.h"
#include "SpectrumDSP.h"

#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "Selecciona una placa ESP32-S3 en Arduino IDE."
#endif

// -------------------- Configuracion de hardware (Etapa 1) --------------------
constexpr size_t BLOCK_FRAMES = 128;  // 8 ms por bloque a Fs = 16000 Hz.
constexpr float MAX_OUTPUT_GAIN = 0.5f;
constexpr float MIC_INPUT_GAIN = 1.0f;

constexpr int PIN_BCLK = 4;
constexpr int PIN_WS = 5;
constexpr int PIN_MIC_SD = 10;
constexpr int PIN_AMP_DIN = 7;
constexpr int PIN_SDA = 8;
constexpr int PIN_SCL = 9;
constexpr uint8_t ADS_ADDRESS = 0x48;
constexpr float POT_SUPPLY_V = 3.3f;

// -------------------- Modos de operacion Etapa 2 --------------------
enum class AudioOutMode {
    Mute = 0,
    MicLoopback = 1,
    MicEcho = 2,
    SynthOut = 3
};

enum class ViewMode {
    Summary = 0,
    Plotter = 1,      // 50 bins (0..8000 Hz) para Serial Plotter Arduino IDE.
    PlotterZoom = 2,  // 50 bins (0..2000 Hz) para tonos/notas en Serial Plotter.
    Csv = 3,          // Stream continuo para Python/MATLAB.
    Off = 4
};

enum class PotRole {
    Off = 0,
    Gain = 1,         // Ganancia de salida (0..0.5), como en Etapa 1.
    GateDb = 2        // Umbral de deteccion (-70..-20 dBFS).
};

struct SystemConfig {
    size_t fftN = 1024;
    size_t hopSamples = 256;  // 75% solapamiento (16 ms a 16 kHz -> 62.5 FPS).
    dsp::WindowType window = dsp::WindowType::Hann;
    dsp::SourceMode source = dsp::SourceMode::Mic;
    AudioOutMode outMode = AudioOutMode::Mute;
    ViewMode view = ViewMode::Summary;
    PotRole potRole = PotRole::Off;
    float gain = 0.25f;
    float wet = 0.5f;
    size_t delaySamples = dsp::kDefaultDelaySamples;
    float gateDb = -52.0f;
    float sinFreq1 = 1000.0f;
    float sinFreq2 = 2500.0f;
    float chirpF0 = 200.0f;
    float chirpF1 = 3500.0f;
    float chirpDur = 3.0f;
    bool resetAudio = false;
};

struct PerfStats {
    uint32_t frames = 0;
    uint32_t droppedHops = 0;
    uint32_t minTotalUs = UINT32_MAX;
    uint32_t maxTotalUs = 0;
    uint64_t sumTotalUs = 0;
    uint32_t lastWinUs = 0;
    uint32_t lastFftUs = 0;
    uint32_t lastMagUs = 0;
    uint32_t lastTotalUs = 0;
    float measuredFps = 0.0f;
};

struct Snapshot {
    uint32_t seq = 0;
    uint32_t timestampMs = 0;
    dsp::AnalysisResult result;
    float mag[dsp::kMaxBins];
    float magDb[dsp::kMaxBins];
};

// -------------------- Estado global y buffers --------------------
SystemConfig sysCfg;
portMUX_TYPE cfgMux = portMUX_INITIALIZER_UNLOCKED;

dsp::Echo echoEffect;
dsp::SynthGenerator synthGen(dsp::kSampleRate);
dsp::SpectrumAnalyzer analyzer;
dsp::SpectrumAnalyzer auxAnalyzer;  // Usado solo en loop() para val/cmpwin/testapp/perf.

i2s_chan_handle_t txChannel = nullptr;
i2s_chan_handle_t rxChannel = nullptr;
int32_t rxBuffer[2 * BLOCK_FRAMES];
int32_t txBuffer[2 * BLOCK_FRAMES];

// Buffer circular de analisis alimentado por audioTask (Core 0).
constexpr size_t kRingSize = 2048;
float analysisRing[kRingSize];
size_t ringWriteIdx = 0;
size_t samplesSinceHop = 0;

// Transferencia de bloque N-muestras hacia fftTask (Core 1).
float fftStaging[dsp::kMaxFftN];
float fftLocalInput[dsp::kMaxFftN];
float lastCapturedFrame[dsp::kMaxFftN];
size_t lastCapturedN = 1024;
volatile bool fftPending = false;
volatile uint32_t droppedHopsCount = 0;
portMUX_TYPE stageMux = portMUX_INITIALIZER_UNLOCKED;

// Snapshot publicado para loop() / Serial.
Snapshot latestSnapshot;
portMUX_TYPE snapMux = portMUX_INITIALIZER_UNLOCKED;
PerfStats perfStats;
portMUX_TYPE perfMux = portMUX_INITIALIZER_UNLOCKED;

TaskHandle_t fftTaskHandle = nullptr;
bool adsAvailable = false;
uint32_t ioErrors = 0;
uint32_t clipCount = 0;

// Grabacion en RAM de espectrograma STFT (sin perdida por puerto serie).
constexpr size_t kMaxRecFrames = 140;  // 140 * 513 bytes ~ 71 kB.
uint8_t recSpecDb[kMaxRecFrames][dsp::kMaxBins];
float recPeakHz[kMaxRecFrames];
float recRmsDb[kMaxRecFrames];
uint32_t recTimeMs[kMaxRecFrames];
volatile bool recActive = false;
volatile bool recFinished = false;
size_t recTargetFrames = 0;
size_t recCount = 0;
size_t recFftN = 1024;
size_t recHop = 256;
dsp::WindowType recWindow = dsp::WindowType::Hann;
uint32_t recStartMs = 0;

char cmdBuffer[96];
size_t cmdLen = 0;
bool cmdOverflow = false;

// Prototipos explicitos para Arduino IDE.
SystemConfig readConfig(bool consumeReset = false);
void writeConfig(const SystemConfig &c);

SystemConfig readConfig(bool consumeReset) {
    portENTER_CRITICAL(&cfgMux);
    SystemConfig copy = sysCfg;
    if (consumeReset) sysCfg.resetAudio = false;
    else copy.resetAudio = false;
    portEXIT_CRITICAL(&cfgMux);
    return copy;
}

void writeConfig(const SystemConfig &c) {
    portENTER_CRITICAL(&cfgMux);
    const bool pendingReset = sysCfg.resetAudio;
    sysCfg = c;
    sysCfg.resetAudio = pendingReset || c.resetAudio;
    portEXIT_CRITICAL(&cfgMux);
}

// -------------------- ADS1115 (I2C) --------------------
bool adsWriteRegister(uint8_t reg, uint16_t value) {
    Wire.beginTransmission(ADS_ADDRESS);
    Wire.write(reg);
    Wire.write(uint8_t(value >> 8));
    Wire.write(uint8_t(value & 0xff));
    return Wire.endTransmission() == 0;
}

bool adsReadRegister(uint8_t reg, int16_t &value) {
    Wire.beginTransmission(ADS_ADDRESS);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(ADS_ADDRESS, uint8_t(2)) != 2) return false;
    const uint16_t high = uint16_t(Wire.read());
    const uint16_t low = uint16_t(Wire.read());
    value = int16_t((high << 8) | low);
    return true;
}

void updatePot() {
    static uint32_t lastReadMs = 0;
    SystemConfig cfg = readConfig();
    if (cfg.potRole == PotRole::Off || !adsAvailable || millis() - lastReadMs < 25) return;
    lastReadMs = millis();

    int16_t raw = 0;
    if (!adsReadRegister(0x00, raw)) {
        adsAvailable = false;
        cfg.potRole = PotRole::Off;
        writeConfig(cfg);
        Serial.println("ADS1115 dejo de responder; control por potenciometro desactivado.");
        return;
    }

    const float voltage = fmaxf(0.0f, float(raw) * 0.000125f);
    const float fraction = fminf(1.0f, voltage / POT_SUPPLY_V);
    if (cfg.potRole == PotRole::Gain) {
        cfg.gain = fraction * MAX_OUTPUT_GAIN;
    } else if (cfg.potRole == PotRole::GateDb) {
        cfg.gateDb = -70.0f + fraction * 50.0f;  // -70 .. -20 dBFS
    }
    writeConfig(cfg);
}

// -------------------- Audio I2S (Core 0) --------------------
int32_t toPcm32(float sample, uint32_t &clips) {
    if (sample > 0.99999988f) { ++clips; return INT32_MAX; }
    if (sample < -1.0f) { ++clips; return INT32_MIN; }
    return int32_t(double(sample) * 2147483648.0);
}

void syncSynthAndEcho(const SystemConfig &c) {
    static dsp::SourceMode lastSrc = dsp::SourceMode::Mic;
    static float lastF1 = 0.0f, lastF2 = 0.0f, lastC0 = 0.0f, lastC1 = 0.0f, lastCd = 0.0f;

    echoEffect.setGain(c.gain);
    echoEffect.setWet(c.wet);
    echoEffect.setDelaySamples(c.delaySamples);
    if (c.outMode == AudioOutMode::MicEcho) {
        echoEffect.setMode(dsp::Mode::Echo);
    } else {
        echoEffect.setMode(dsp::Mode::Loopback);
    }
    if (c.resetAudio) {
        echoEffect.reset();
        synthGen.reset();
    }

    const bool srcChanged = (c.source != lastSrc) ||
                            (c.sinFreq1 != lastF1) || (c.sinFreq2 != lastF2) ||
                            (c.chirpF0 != lastC0) || (c.chirpF1 != lastC1) ||
                            (c.chirpDur != lastCd);
    if (srcChanged) {
        lastSrc = c.source;
        lastF1 = c.sinFreq1;
        lastF2 = c.sinFreq2;
        lastC0 = c.chirpF0;
        lastC1 = c.chirpF1;
        lastCd = c.chirpDur;
        switch (c.source) {
            case dsp::SourceMode::Mic: synthGen.setMic(); break;
            case dsp::SourceMode::Sine: synthGen.setSine(c.sinFreq1); break;
            case dsp::SourceMode::DualTone: synthGen.setDual(c.sinFreq1, c.sinFreq2); break;
            case dsp::SourceMode::Chirp: synthGen.setChirp(c.chirpF0, c.chirpF1, c.chirpDur); break;
            case dsp::SourceMode::Scale: synthGen.setScale(); break;
        }
    }
}

void audioTask(void *) {
    while (true) {
        size_t bytesRead = 0;
        const esp_err_t readErr = i2s_channel_read(
            rxChannel, rxBuffer, sizeof(rxBuffer), &bytesRead, 100);
        if (readErr != ESP_OK || bytesRead != sizeof(rxBuffer)) {
            ++ioErrors;
            vTaskDelay(1);
            continue;
        }

        const SystemConfig c = readConfig(true);
        syncSynthAndEcho(c);

        for (size_t i = 0; i < BLOCK_FRAMES; ++i) {
            const float micSample =
                float(rxBuffer[2 * i]) * (1.0f / 2147483648.0f) * MIC_INPUT_GAIN;
            const float x = (c.source == dsp::SourceMode::Mic)
                            ? micSample
                            : synthGen.nextSample();

            // Guardar en el buffer circular de analisis STFT.
            analysisRing[ringWriteIdx] = x;
            ringWriteIdx = (ringWriteIdx + 1) % kRingSize;
            ++samplesSinceHop;

            if (samplesSinceHop >= c.hopSamples) {
                samplesSinceHop = 0;
                portENTER_CRITICAL(&stageMux);
                if (!fftPending) {
                    const size_t n = c.fftN;
                    size_t idx = (ringWriteIdx + kRingSize - n) % kRingSize;
                    for (size_t k = 0; k < n; ++k) {
                        fftStaging[k] = analysisRing[idx];
                        idx = (idx + 1) % kRingSize;
                    }
                    fftPending = true;
                    portEXIT_CRITICAL(&stageMux);
                    if (fftTaskHandle != nullptr) {
                        xTaskNotifyGive(fftTaskHandle);
                    }
                } else {
                    ++droppedHopsCount;
                    portEXIT_CRITICAL(&stageMux);
                }
            }

            // Salida hacia parlante MAX98357A.
            float y = 0.0f;
            switch (c.outMode) {
                case AudioOutMode::Mute:
                    y = 0.0f;
                    break;
                case AudioOutMode::MicLoopback:
                case AudioOutMode::MicEcho:
                    y = echoEffect.process(micSample);
                    break;
                case AudioOutMode::SynthOut:
                    y = c.gain * x;
                    break;
            }
            const int32_t pcm = toPcm32(y, clipCount);
            txBuffer[2 * i] = pcm;
            txBuffer[2 * i + 1] = pcm;
        }

        size_t bytesWritten = 0;
        const esp_err_t writeErr = i2s_channel_write(
            txChannel, txBuffer, sizeof(txBuffer), &bytesWritten, 100);
        if (writeErr != ESP_OK || bytesWritten != sizeof(txBuffer)) {
            ++ioErrors;
        }
    }
}

void startAudio() {
    i2s_chan_config_t channelConfig =
        I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    channelConfig.dma_desc_num = 6;
    channelConfig.dma_frame_num = BLOCK_FRAMES;
    channelConfig.auto_clear = true;
    ESP_ERROR_CHECK(i2s_new_channel(&channelConfig, &txChannel, &rxChannel));

    i2s_std_config_t config = {};
    config.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(dsp::kSampleRate);
    config.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
        I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO);
    config.gpio_cfg.mclk = I2S_GPIO_UNUSED;
    config.gpio_cfg.bclk = gpio_num_t(PIN_BCLK);
    config.gpio_cfg.ws = gpio_num_t(PIN_WS);
    config.gpio_cfg.din = gpio_num_t(PIN_MIC_SD);
    config.gpio_cfg.dout = gpio_num_t(PIN_AMP_DIN);
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(txChannel, &config));
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(rxChannel, &config));

    size_t loaded = 0;
    ESP_ERROR_CHECK(i2s_channel_preload_data(
        txChannel, txBuffer, sizeof(txBuffer), &loaded));
    ESP_ERROR_CHECK(i2s_channel_enable(txChannel));
    ESP_ERROR_CHECK(i2s_channel_enable(rxChannel));

    BaseType_t okAudio = xTaskCreatePinnedToCore(
        audioTask, "audio", 4096, nullptr, 5, nullptr, 0);
    if (okAudio != pdPASS) {
        Serial.println("ERROR: no se pudo crear audioTask.");
        while (true) delay(1000);
    }
}

// -------------------- Tarea FFT / STFT (Core 1) --------------------
uint8_t quantizeDb(float db) {
    float clamped = db;
    if (clamped < -100.0f) clamped = -100.0f;
    if (clamped > 0.0f) clamped = 0.0f;
    return uint8_t(lroundf((clamped + 100.0f) * 2.55f));
}

float dequantizeDb(uint8_t q) {
    return (float(q) / 2.55f) - 100.0f;
}

void fftTask(void *) {
    uint32_t fpsWindowStartMs = millis();
    uint32_t fpsFrames = 0;
    float currentFps = 0.0f;
    uint32_t seqCounter = 0;

    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        const SystemConfig cfg = readConfig();
        size_t n = cfg.fftN;
        portENTER_CRITICAL(&stageMux);
        const bool ready = fftPending;
        if (ready) {
            memcpy(fftLocalInput, fftStaging, n * sizeof(float));
            memcpy(lastCapturedFrame, fftStaging, n * sizeof(float));
            lastCapturedN = n;
            fftPending = false;
        }
        const uint32_t dropped = droppedHopsCount;
        portEXIT_CRITICAL(&stageMux);

        if (!ready) continue;

        analyzer.configure(n, cfg.window);
        analyzer.setGateDb(cfg.gateDb);
        const bool removeDc = (cfg.source == dsp::SourceMode::Mic);
        const dsp::AnalysisResult res = analyzer.analyze(fftLocalInput, removeDc, true);
        const size_t bins = analyzer.numBins();

        // Actualizar estadisticas de desempeno.
        ++fpsFrames;
        const uint32_t nowMs = millis();
        if (nowMs - fpsWindowStartMs >= 1000) {
            currentFps = float(fpsFrames) * 1000.0f / float(nowMs - fpsWindowStartMs);
            fpsFrames = 0;
            fpsWindowStartMs = nowMs;
        }

        portENTER_CRITICAL(&perfMux);
        ++perfStats.frames;
        perfStats.droppedHops = dropped;
        if (res.totalUs < perfStats.minTotalUs) perfStats.minTotalUs = res.totalUs;
        if (res.totalUs > perfStats.maxTotalUs) perfStats.maxTotalUs = res.totalUs;
        perfStats.sumTotalUs += res.totalUs;
        perfStats.lastWinUs = res.winUs;
        perfStats.lastFftUs = res.fftUs;
        perfStats.lastMagUs = res.magUs;
        perfStats.lastTotalUs = res.totalUs;
        perfStats.measuredFps = currentFps;
        portEXIT_CRITICAL(&perfMux);

        // Grabacion STFT en RAM si esta activa.
        if (recActive) {
            if (recCount < recTargetFrames && recCount < kMaxRecFrames) {
                if (recCount == 0) {
                    recFftN = n;
                    recHop = cfg.hopSamples;
                    recWindow = cfg.window;
                    recStartMs = nowMs;
                }
                const float *dbArr = analyzer.magnitudeDb();
                for (size_t k = 0; k < bins; ++k) {
                    recSpecDb[recCount][k] = quantizeDb(dbArr[k]);
                }
                recPeakHz[recCount] = (res.state == dsp::SignalState::Silence) ? 0.0f : res.interpFreqHz;
                recRmsDb[recCount] = res.rmsDb;
                recTimeMs[recCount] = nowMs - recStartMs;
                ++recCount;
                if (recCount >= recTargetFrames || recCount >= kMaxRecFrames) {
                    recActive = false;
                    recFinished = true;
                }
            }
        }

        // Publicar snapshot para serial.
        ++seqCounter;
        portENTER_CRITICAL(&snapMux);
        latestSnapshot.seq = seqCounter;
        latestSnapshot.timestampMs = nowMs;
        latestSnapshot.result = res;
        memcpy(latestSnapshot.mag, analyzer.magnitude(), bins * sizeof(float));
        memcpy(latestSnapshot.magDb, analyzer.magnitudeDb(), bins * sizeof(float));
        portEXIT_CRITICAL(&snapMux);
    }
}

// -------------------- Tareas evaluables: comandos de validacion --------------------
void runValidationTarea1() {
    // Senal determinista: mezcla de tonos en centro de bin (1000, 2500 Hz) y fuera de bin (440 Hz).
    const SystemConfig cfg = readConfig();
    const size_t n = cfg.fftN;
    static float testX[dsp::kMaxFftN];
    for (size_t i = 0; i < n; ++i) {
        const float t = float(i) / float(dsp::kSampleRate);
        testX[i] = 0.50f * sinf(2.0f * float(M_PI) * 1000.0f * t)
                 + 0.25f * sinf(2.0f * float(M_PI) * 2500.0f * t)
                 + 0.10f * cosf(2.0f * float(M_PI) * 440.0f * t);
    }

    auxAnalyzer.begin(dsp::kSampleRate, n, cfg.window);
    const dsp::AnalysisResult res = auxAnalyzer.analyze(testX, false, false);
    const size_t bins = auxAnalyzer.numBins();
    const float *mag = auxAnalyzer.magnitude();
    const float *db = auxAnalyzer.magnitudeDb();

    Serial.println("VAL_START");
    Serial.printf("META,Fs=%lu,N=%u,window=%s,cg=%.6f,df=%.6f,fft_us=%lu\n",
                  (unsigned long)dsp::kSampleRate,
                  (unsigned)n,
                  dsp::windowName(cfg.window),
                  auxAnalyzer.coherentGain(),
                  res.dfHz,
                  (unsigned long)res.totalUs);
    for (size_t i = 0; i < n; ++i) {
        Serial.printf("T,%u,%.7f\n", (unsigned)i, testX[i]);
    }
    for (size_t k = 0; k < bins; ++k) {
        Serial.printf("S,%u,%.3f,%.7f,%.2f\n",
                      (unsigned)k, float(k) * res.dfHz, mag[k], db[k]);
    }
    Serial.println("VAL_END");
}

void runCompareWindowsTarea4() {
    // Congela la misma ventana de N muestras y compara Rect vs Hann vs Hamming.
    const SystemConfig cfg = readConfig();
    static float frozen[dsp::kMaxFftN];
    size_t n = cfg.fftN;

    portENTER_CRITICAL(&stageMux);
    if (lastCapturedN == n) {
        memcpy(frozen, lastCapturedFrame, n * sizeof(float));
    } else {
        n = cfg.fftN;
        for (size_t i = 0; i < n; ++i) {
            const float t = float(i) / float(dsp::kSampleRate);
            frozen[i] = 0.5f * sinf(2.0f * float(M_PI) * 1007.8125f * t);
        }
    }
    portEXIT_CRITICAL(&stageMux);

    // Si el usuario esta con microfono en silencio, avisar o usar la senal capturada tal cual.
    static float rectMag[dsp::kMaxBins], rectDb[dsp::kMaxBins];
    static float hannMag[dsp::kMaxBins], hannDb[dsp::kMaxBins];
    static float hammMag[dsp::kMaxBins], hammDb[dsp::kMaxBins];

    auxAnalyzer.begin(dsp::kSampleRate, n, dsp::WindowType::Rect);
    const size_t bins = auxAnalyzer.numBins();
    const float df = auxAnalyzer.deltaF();
    const bool removeDc = (cfg.source == dsp::SourceMode::Mic);

    auxAnalyzer.analyze(frozen, removeDc, false);
    memcpy(rectMag, auxAnalyzer.magnitude(), bins * sizeof(float));
    memcpy(rectDb, auxAnalyzer.magnitudeDb(), bins * sizeof(float));

    auxAnalyzer.configure(n, dsp::WindowType::Hann);
    auxAnalyzer.analyze(frozen, removeDc, false);
    memcpy(hannMag, auxAnalyzer.magnitude(), bins * sizeof(float));
    memcpy(hannDb, auxAnalyzer.magnitudeDb(), bins * sizeof(float));

    auxAnalyzer.configure(n, dsp::WindowType::Hamming);
    auxAnalyzer.analyze(frozen, removeDc, false);
    memcpy(hammMag, auxAnalyzer.magnitude(), bins * sizeof(float));
    memcpy(hammDb, auxAnalyzer.magnitudeDb(), bins * sizeof(float));

    Serial.println("CMPWIN_START");
    Serial.printf("META,Fs=%lu,N=%u,df=%.6f,source=%s\n",
                  (unsigned long)dsp::kSampleRate, (unsigned)n, df,
                  dsp::sourceModeName(cfg.source));
    Serial.println("k,freq_hz,rect_mag,rect_db,hann_mag,hann_db,hamm_mag,hamm_db");
    for (size_t k = 0; k < bins; ++k) {
        Serial.printf("%u,%.3f,%.6f,%.2f,%.6f,%.2f,%.6f,%.2f\n",
                      (unsigned)k, float(k) * df,
                      rectMag[k], rectDb[k],
                      hannMag[k], hannDb[k],
                      hammMag[k], hammDb[k]);
    }
    Serial.println("CMPWIN_END");
}

void runPitchAccuracyTestTarea7() {
    struct TestTone { float hz; const char *expectedNote; };
    static constexpr TestTone kTests[] = {
        {261.6256f, "C4"},
        {293.6648f, "D4"},
        {329.6276f, "E4"},
        {349.2282f, "F4"},
        {391.9954f, "G4"},
        {440.0000f, "A4"},
        {493.8833f, "B4"},
        {523.2511f, "C5"},
        {880.0000f, "A5"},
        {1000.0000f, "B5"}  // B5 es 987.77 Hz (+21.3 cents).
    };

    const SystemConfig cfg = readConfig();
    const size_t n = cfg.fftN;
    auxAnalyzer.begin(dsp::kSampleRate, n, cfg.window);
    auxAnalyzer.setGateDb(-60.0f);

    static float buf[dsp::kMaxFftN];
    double sumAbsErrHz = 0.0;
    float maxAbsErrHz = 0.0f;
    size_t exactNoteMatches = 0;
    const size_t total = sizeof(kTests) / sizeof(kTests[0]);

    Serial.println("\n=== Prueba de exactitud: Detector de Tono/Nota (Tarea 7) ===");
    Serial.printf("Parametros: Fs=%lu Hz, N=%u, df=%.3f Hz, ventana=%s\n",
                  (unsigned long)dsp::kSampleRate, (unsigned)n,
                  auxAnalyzer.deltaF(), dsp::windowName(cfg.window));
    Serial.println("Esperado_Hz | Detectado_Hz | Error_Hz | Nota_Esp | Nota_Det | Cents");
    for (size_t i = 0; i < total; ++i) {
        for (size_t s = 0; s < n; ++s) {
            buf[s] = 0.35f * sinf(2.0f * float(M_PI) * kTests[i].hz * float(s) / float(dsp::kSampleRate));
        }
        const dsp::AnalysisResult r = auxAnalyzer.analyze(buf, false, false);
        const float errHz = fabsf(r.interpFreqHz - kTests[i].hz);
        sumAbsErrHz += errHz;
        if (errHz > maxAbsErrHz) maxAbsErrHz = errHz;
        if (strcmp(r.noteName, kTests[i].expectedNote) == 0) ++exactNoteMatches;

        Serial.printf("%11.2f | %12.2f | %8.3f | %8s | %8s | %+6.2f\n",
                      kTests[i].hz, r.interpFreqHz, errHz,
                      kTests[i].expectedNote, r.noteName, r.centsError);
    }
    Serial.printf("Error medio: %.3f Hz | Error max: %.3f Hz | Notas exactas: %u/%u (%.1f%%)\n\n",
                  float(sumAbsErrHz / double(total)),
                  maxAbsErrHz,
                  (unsigned)exactNoteMatches, (unsigned)total,
                  100.0f * float(exactNoteMatches) / float(total));
}

void runPerformanceBenchmarkTarea8() {
    static constexpr size_t kSizes[3] = {256, 512, 1024};
    static float benchSig[dsp::kMaxFftN];
    for (size_t i = 0; i < dsp::kMaxFftN; ++i) {
        benchSig[i] = 0.3f * sinf(2.0f * float(M_PI) * 1000.0f * float(i) / float(dsp::kSampleRate));
    }

    auxAnalyzer.begin(dsp::kSampleRate, 1024, dsp::WindowType::Hann);

    Serial.println("\n=== Benchmark de desempeno esp-dsp FFT (Tarea 8) ===");
    Serial.println("N    | df (Hz) | win (us) | fft (us) | mag (us) | total (us) | total (ms) | max FPS");
    for (size_t s = 0; s < 3; ++s) {
        const size_t n = kSizes[s];
        auxAnalyzer.configure(n, dsp::WindowType::Hann);
        uint64_t sumWin = 0, sumFft = 0, sumMag = 0, sumTot = 0;
        constexpr int kRuns = 50;
        for (int r = 0; r < kRuns; ++r) {
            const dsp::AnalysisResult res = auxAnalyzer.analyze(benchSig, false, false);
            sumWin += res.winUs;
            sumFft += res.fftUs;
            sumMag += res.magUs;
            sumTot += res.totalUs;
        }
        const float avgWin = float(sumWin) / kRuns;
        const float avgFft = float(sumFft) / kRuns;
        const float avgMag = float(sumMag) / kRuns;
        const float avgTot = float(sumTot) / kRuns;
        const float maxFps = 1000000.0f / fmaxf(avgTot, 1.0f);
        Serial.printf("%-4u | %7.3f | %8.1f | %8.1f | %8.1f | %10.1f | %10.3f | %7.1f\n",
                      (unsigned)n, auxAnalyzer.deltaF(), avgWin, avgFft, avgMag, avgTot, avgTot / 1000.0f, maxFps);
    }

    portENTER_CRITICAL(&perfMux);
    const PerfStats ps = perfStats;
    portEXIT_CRITICAL(&perfMux);
    const SystemConfig cfg = readConfig();
    const float theoFps = float(dsp::kSampleRate) / float(cfg.hopSamples);
    const float hopMs = 1000.0f * float(cfg.hopSamples) / float(dsp::kSampleRate);
    const float avgLiveUs = (ps.frames > 0) ? float(ps.sumTotalUs / ps.frames) : 0.0f;

    Serial.printf("\nEn vivo (N=%u, hop=%u -> %.1f ms, %.2f FPS teoricos):\n",
                  (unsigned)cfg.fftN, (unsigned)cfg.hopSamples, hopMs, theoFps);
    Serial.printf("  Cuadros=%lu | Perdidos=%lu | FPS medido=%.2f\n",
                  (unsigned long)ps.frames, (unsigned long)ps.droppedHops, ps.measuredFps);
    Serial.printf("  Tiempo total por cuadro: min=%lu us | prom=%.1f us (%.3f ms) | max=%lu us\n\n",
                  (unsigned long)(ps.minTotalUs == UINT32_MAX ? 0 : ps.minTotalUs),
                  avgLiveUs, avgLiveUs / 1000.0f, (unsigned long)ps.maxTotalUs);
}

void dumpRecordedSpectrogram() {
    const size_t bins = (recFftN / 2) + 1;
    const float df = float(dsp::kSampleRate) / float(recFftN);
    Serial.println("SPEC_START");
    Serial.printf("META,Fs=%lu,N=%u,hop=%u,window=%s,df=%.6f,frames=%u\n",
                  (unsigned long)dsp::kSampleRate,
                  (unsigned)recFftN,
                  (unsigned)recHop,
                  dsp::windowName(recWindow),
                  df,
                  (unsigned)recCount);
    for (size_t f = 0; f < recCount; ++f) {
        Serial.printf("F,%u,%lu,%.2f,%.2f",
                      (unsigned)f,
                      (unsigned long)recTimeMs[f],
                      recPeakHz[f],
                      recRmsDb[f]);
        for (size_t k = 0; k < bins; ++k) {
            const int db10 = int(lroundf(dequantizeDb(recSpecDb[f][k]) * 10.0f));
            Serial.printf(",%d", db10);
        }
        Serial.println();
    }
    Serial.println("SPEC_END");
}

// -------------------- Visualizacion en tiempo real --------------------
void emitRealtimeView(const Snapshot &snap, const SystemConfig &cfg) {
    static uint32_t lastPrintMs = 0;
    const size_t bins = (snap.result.fftN / 2) + 1;

    if (cfg.view == ViewMode::Off) return;

    if (cfg.view == ViewMode::Summary) {
        const bool isEvent = snap.result.onsetFlag;
        if (!isEvent && (millis() - lastPrintMs < 250)) return;
        lastPrintMs = millis();

        const dsp::AnalysisResult &r = snap.result;
        Serial.printf("[%s] ", dsp::signalStateName(r.state));
        if (r.state == dsp::SignalState::Tone) {
            Serial.printf("f=%.1fHz (bin=%.1fHz) Nota=%s (%+.1fc) | ",
                          r.interpFreqHz, r.binFreqHz, r.noteName, r.centsError);
        } else if (r.state == dsp::SignalState::Event) {
            Serial.printf("ONSET! flux=%.3f f_pico=%.1fHz | ",
                          r.spectralFlux, r.interpFreqHz);
        } else if (r.state == dsp::SignalState::Broadband) {
            Serial.printf("f_pico=%.1fHz | ", r.interpFreqHz);
        }
        Serial.printf("RMS=%.1fdB Pico=%.1fdB | %s N=%u df=%.2fHz | FFT=%luus\n",
                      r.rmsDb, r.peakDb, dsp::windowName(r.window),
                      (unsigned)r.fftN, r.dfHz, (unsigned long)r.totalUs);
        return;
    }

    if (cfg.view == ViewMode::Plotter || cfg.view == ViewMode::PlotterZoom) {
        if (millis() - lastPrintMs < 180) return;
        lastPrintMs = millis();

        // 50 puntos coinciden con la ventana estandar del Serial Plotter de Arduino IDE.
        constexpr size_t kPlotPoints = 50;
        const float maxPlotHz = (cfg.view == ViewMode::PlotterZoom) ? 2000.0f : 8000.0f;
        const size_t maxBinLimit = min(bins - 1, size_t(lroundf(maxPlotHz / snap.result.dfHz)));
        for (size_t p = 0; p < kPlotPoints; ++p) {
            const size_t b0 = max(size_t(1), (p * maxBinLimit) / kPlotPoints);
            const size_t b1 = max(b0 + 1, ((p + 1) * maxBinLimit) / kPlotPoints);
            float peakDb = dsp::kMinDbFloor;
            for (size_t b = b0; b <= min(b1, bins - 1); ++b) {
                if (snap.magDb[b] > peakDb) peakDb = snap.magDb[b];
            }
            // Desplazado +100 dB para grafica positiva (0..100 dB arriba del piso).
            Serial.println(fmaxf(0.0f, peakDb + 100.0f), 2);
        }
        return;
    }

    if (cfg.view == ViewMode::Csv) {
        // Limitar tasa segun baudrate actual (115200 -> ~100 ms; 921600 -> cada frame).
        const uint32_t minPeriodMs = (Serial.baudRate() >= 460800) ? 0 : 90;
        if (millis() - lastPrintMs < minPeriodMs) return;
        lastPrintMs = millis();

        const dsp::AnalysisResult &r = snap.result;
        Serial.printf("F,%lu,%lu,%u,%.4f,%s,%.2f,%s,%.2f,%lu",
                      (unsigned long)snap.seq,
                      (unsigned long)snap.timestampMs,
                      (unsigned)r.fftN,
                      r.dfHz,
                      dsp::windowName(r.window),
                      (r.state == dsp::SignalState::Silence) ? 0.0f : r.interpFreqHz,
                      r.noteName,
                      r.rmsDb,
                      (unsigned long)r.totalUs);
        for (size_t k = 0; k < bins; ++k) {
            const int db10 = int(lroundf(snap.magDb[k] * 10.0f));
            Serial.printf(",%d", db10);
        }
        Serial.println();
    }
}

// -------------------- Interfaz de comandos por Serial --------------------
void printHelp() {
    Serial.println("\n=== PDS Etapa 2: FFT y Analisis Espectral (ESP32-S3) ===");
    Serial.println("Visualizacion:");
    Serial.println("  v summary      -> Resumen en vivo (tono, nota, RMS, evento, FFT us)");
    Serial.println("  v plotter      -> 50 bandas (0..8 kHz) para Serial Plotter Arduino");
    Serial.println("  v zoom         -> 50 bandas (0..2 kHz) para tonos/notas en Serial Plotter");
    Serial.println("  v csv          -> Stream CSV continuo para Python/MATLAB");
    Serial.println("  v off          -> Pausar impresion en vivo");
    Serial.println("Parametros FFT / STFT:");
    Serial.println("  n 256|512|1024 -> Tamano de FFT (cambia df = Fs/N)");
    Serial.println("  hop 128|256|512-> Paso STFT (solapamiento)");
    Serial.println("  w rect|hann|hamm -> Ventana (Rectangular, Hann, Hamming)");
    Serial.println("  thr -52        -> Umbral puerta de ruido en dBFS (-85..-10)");
    Serial.println("Entrada y salida de audio:");
    Serial.println("  src mic        -> Microfono INMP441 (por defecto)");
    Serial.println("  src sin 1000   -> Tono sintetico de frecuencia f Hz");
    Serial.println("  src dual f1 f2 -> Dos tonos sinteticos");
    Serial.println("  src chirp f0 f1 seg -> Barrido lineal (ej: src chirp 200 3500 3)");
    Serial.println("  src scale      -> Escala musical Do Mayor (C4..C5)");
    Serial.println("  out mute|mic|echo|synth -> Salida al parlante MAX98357A");
    Serial.println("  g 0.25         -> Ganancia de salida (0..0.5)");
    Serial.println("  p 0|1|2        -> Pot ADS1115 (0:off, 1:ganancia, 2:umbral dB)");
    Serial.println("Pruebas y captura para informe/video:");
    Serial.println("  val            -> Tarea 1: Exporta senal + FFT esp-dsp (validar en Python)");
    Serial.println("  cmpwin         -> Tarea 4: Compara Rect vs Hann vs Hamming en misma senal");
    Serial.println("  rec 2.5        -> Tarea 5/6: Graba espectrograma STFT en RAM y exporta CSV");
    Serial.println("  testapp        -> Tarea 7: Prueba exactitud detector de tono/nota");
    Serial.println("  perf           -> Tarea 8: Benchmark FFT (256/512/1024) y FPS reales");
    Serial.println("  baud 921600    -> Cambia baudrate Serial (reiniciar monitor al nuevo valor)");
    Serial.println("  ?              -> Mostrar esta ayuda\n");
}

void handleCommand(const char *rawLine) {
    char line[96];
    strncpy(line, rawLine, sizeof(line) - 1);
    line[sizeof(line) - 1] = '\0';

    char *tok = strtok(line, " \t");
    if (!tok) return;

    SystemConfig cfg = readConfig();

    if (strcmp(tok, "?") == 0 || strcmp(tok, "help") == 0) {
        printHelp();
        return;
    }

    if (strcmp(tok, "v") == 0) {
        char *arg = strtok(nullptr, " \t");
        if (!arg) { Serial.println("Falta modo: summary|plotter|zoom|csv|off"); return; }
        if (strcmp(arg, "summary") == 0) cfg.view = ViewMode::Summary;
        else if (strcmp(arg, "plotter") == 0) cfg.view = ViewMode::Plotter;
        else if (strcmp(arg, "zoom") == 0) cfg.view = ViewMode::PlotterZoom;
        else if (strcmp(arg, "csv") == 0) cfg.view = ViewMode::Csv;
        else if (strcmp(arg, "off") == 0) cfg.view = ViewMode::Off;
        else { Serial.println("Modo desconocido."); return; }
        writeConfig(cfg);
        if (cfg.view != ViewMode::Plotter && cfg.view != ViewMode::PlotterZoom) {
            Serial.printf("Vista: %s\n", arg);
        }
        return;
    }

    if (strcmp(tok, "n") == 0) {
        char *arg = strtok(nullptr, " \t");
        int n = arg ? atoi(arg) : 0;
        if (n != 256 && n != 512 && n != 1024) {
            Serial.println("N permitido: 256, 512 o 1024.");
            return;
        }
        cfg.fftN = size_t(n);
        if (cfg.hopSamples > cfg.fftN) cfg.hopSamples = cfg.fftN / 2;
        writeConfig(cfg);
        Serial.printf("FFT N=%u -> df = %.4f Hz (ventana %.1f ms)\n",
                      (unsigned)cfg.fftN,
                      float(dsp::kSampleRate) / float(cfg.fftN),
                      1000.0f * float(cfg.fftN) / float(dsp::kSampleRate));
        return;
    }

    if (strcmp(tok, "hop") == 0) {
        char *arg = strtok(nullptr, " \t");
        int h = arg ? atoi(arg) : 0;
        if (h != 128 && h != 256 && h != 512) {
            Serial.println("hop permitido: 128, 256 o 512.");
            return;
        }
        cfg.hopSamples = size_t(h);
        writeConfig(cfg);
        Serial.printf("Hop=%u muestras (%.1f ms -> %.2f FPS teoricos, solapamiento %.1f%%)\n",
                      (unsigned)cfg.hopSamples,
                      1000.0f * float(cfg.hopSamples) / float(dsp::kSampleRate),
                      float(dsp::kSampleRate) / float(cfg.hopSamples),
                      100.0f * (1.0f - float(cfg.hopSamples) / float(cfg.fftN)));
        return;
    }

    if (strcmp(tok, "w") == 0) {
        char *arg = strtok(nullptr, " \t");
        if (!arg) { Serial.println("Ventana: rect|hann|hamm"); return; }
        if (strcmp(arg, "rect") == 0) cfg.window = dsp::WindowType::Rect;
        else if (strcmp(arg, "hann") == 0) cfg.window = dsp::WindowType::Hann;
        else if (strcmp(arg, "hamm") == 0) cfg.window = dsp::WindowType::Hamming;
        else { Serial.println("Ventana desconocida (rect|hann|hamm)."); return; }
        writeConfig(cfg);
        Serial.printf("Ventana activa: %s\n", dsp::windowName(cfg.window));
        return;
    }

    if (strcmp(tok, "thr") == 0) {
        char *arg = strtok(nullptr, " \t");
        if (!arg) { Serial.println("Uso: thr -52"); return; }
        cfg.potRole = PotRole::Off;
        cfg.gateDb = fminf(-10.0f, fmaxf(-85.0f, float(atof(arg))));
        writeConfig(cfg);
        Serial.printf("Umbral puerta de ruido: %.1f dBFS\n", cfg.gateDb);
        return;
    }

    if (strcmp(tok, "src") == 0) {
        char *arg = strtok(nullptr, " \t");
        if (!arg) { Serial.println("Fuente: mic|sin|dual|chirp|scale"); return; }
        if (strcmp(arg, "mic") == 0) {
            cfg.source = dsp::SourceMode::Mic;
        } else if (strcmp(arg, "sin") == 0) {
            char *fArg = strtok(nullptr, " \t");
            float f = fArg ? float(atof(fArg)) : 1000.0f;
            cfg.source = dsp::SourceMode::Sine;
            cfg.sinFreq1 = fminf(7800.0f, fmaxf(20.0f, f));
        } else if (strcmp(arg, "dual") == 0) {
            char *f1Arg = strtok(nullptr, " \t");
            char *f2Arg = strtok(nullptr, " \t");
            cfg.source = dsp::SourceMode::DualTone;
            cfg.sinFreq1 = f1Arg ? fminf(7800.0f, fmaxf(20.0f, float(atof(f1Arg)))) : 1000.0f;
            cfg.sinFreq2 = f2Arg ? fminf(7800.0f, fmaxf(20.0f, float(atof(f2Arg)))) : 2500.0f;
        } else if (strcmp(arg, "chirp") == 0) {
            char *a0 = strtok(nullptr, " \t");
            char *a1 = strtok(nullptr, " \t");
            char *ad = strtok(nullptr, " \t");
            cfg.source = dsp::SourceMode::Chirp;
            cfg.chirpF0 = a0 ? float(atof(a0)) : 200.0f;
            cfg.chirpF1 = a1 ? float(atof(a1)) : 3500.0f;
            cfg.chirpDur = ad ? float(atof(ad)) : 3.0f;
        } else if (strcmp(arg, "scale") == 0) {
            cfg.source = dsp::SourceMode::Scale;
        } else {
            Serial.println("Fuente desconocida.");
            return;
        }
        cfg.resetAudio = true;
        writeConfig(cfg);
        Serial.printf("Fuente de analisis: %s\n", dsp::sourceModeName(cfg.source));
        return;
    }

    if (strcmp(tok, "out") == 0) {
        char *arg = strtok(nullptr, " \t");
        if (!arg) { Serial.println("Salida: mute|mic|echo|synth"); return; }
        if (strcmp(arg, "mute") == 0) cfg.outMode = AudioOutMode::Mute;
        else if (strcmp(arg, "mic") == 0) cfg.outMode = AudioOutMode::MicLoopback;
        else if (strcmp(arg, "echo") == 0) cfg.outMode = AudioOutMode::MicEcho;
        else if (strcmp(arg, "synth") == 0) cfg.outMode = AudioOutMode::SynthOut;
        else { Serial.println("Salida desconocida."); return; }
        cfg.resetAudio = true;
        writeConfig(cfg);
        Serial.printf("Salida parlante: %s\n", arg);
        return;
    }

    if (strcmp(tok, "g") == 0) {
        char *arg = strtok(nullptr, " \t");
        if (!arg) return;
        float g = float(atof(arg));
        if (g < 0.0f || g > MAX_OUTPUT_GAIN) {
            Serial.printf("Ganancia fuera de rango (0..%.2f).\n", MAX_OUTPUT_GAIN);
            return;
        }
        if (cfg.potRole == PotRole::Gain) cfg.potRole = PotRole::Off;
        cfg.gain = g;
        writeConfig(cfg);
        Serial.printf("Ganancia manual: %.3f\n", cfg.gain);
        return;
    }

    if (strcmp(tok, "p") == 0) {
        char *arg = strtok(nullptr, " \t");
        int role = arg ? atoi(arg) : -1;
        if (role < 0 || role > 2) { Serial.println("Uso: p 0|1|2"); return; }
        if (role != 0 && !adsAvailable) {
            Serial.println("ADS1115 no disponible.");
            return;
        }
        cfg.potRole = PotRole(role);
        writeConfig(cfg);
        Serial.printf("Potenciometro ADS1115 -> %s\n",
                      role == 0 ? "desactivado" : (role == 1 ? "ganancia salida" : "umbral dBFS"));
        return;
    }

    if (strcmp(tok, "val") == 0) {
        runValidationTarea1();
        return;
    }

    if (strcmp(tok, "cmpwin") == 0) {
        runCompareWindowsTarea4();
        return;
    }

    if (strcmp(tok, "testapp") == 0) {
        runPitchAccuracyTestTarea7();
        return;
    }

    if (strcmp(tok, "perf") == 0) {
        runPerformanceBenchmarkTarea8();
        return;
    }

    if (strcmp(tok, "rec") == 0) {
        char *arg = strtok(nullptr, " \t");
        float sec = arg ? float(atof(arg)) : 2.5f;
        if (sec < 0.2f) sec = 0.2f;
        size_t reqFrames = size_t(lroundf(sec * float(dsp::kSampleRate) / float(cfg.hopSamples)));
        if (reqFrames > kMaxRecFrames) reqFrames = kMaxRecFrames;
        if (reqFrames < 4) reqFrames = 4;

        // Pausar vista en vivo durante la captura para no ensuciar la salida CSV.
        cfg.view = ViewMode::Off;
        writeConfig(cfg);

        recFinished = false;
        recCount = 0;
        recTargetFrames = reqFrames;
        recActive = true;
        const float actualSec = float(reqFrames * cfg.hopSamples) / float(dsp::kSampleRate);
        Serial.printf("Grabando espectrograma STFT: %u cuadros (%.2f s, hop=%u, N=%u)...\n",
                      (unsigned)reqFrames, actualSec, (unsigned)cfg.hopSamples, (unsigned)cfg.fftN);
        return;
    }

    if (strcmp(tok, "baud") == 0) {
        char *arg = strtok(nullptr, " \t");
        long b = arg ? atol(arg) : 0;
        if (b != 115200 && b != 460800 && b != 921600) {
            Serial.println("Baudrate permitido: 115200, 460800 o 921600.");
            return;
        }
        Serial.printf("Cambiando baudrate a %ld...\n", b);
        Serial.flush();
        Serial.updateBaudRate(uint32_t(b));
        return;
    }

    Serial.println("Comando desconocido; escribe ? para ayuda.");
}

void pollSerial() {
    while (Serial.available()) {
        const char ch = char(Serial.read());
        if (ch == '\r') continue;
        if (ch == '\n') {
            cmdBuffer[cmdLen] = '\0';
            if (cmdOverflow) Serial.println("Comando demasiado largo.");
            else if (cmdLen > 0) handleCommand(cmdBuffer);
            cmdLen = 0;
            cmdOverflow = false;
        } else if (cmdLen < sizeof(cmdBuffer) - 1) {
            cmdBuffer[cmdLen++] = ch;
        } else {
            cmdOverflow = true;
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(1000);

    if (!analyzer.begin(dsp::kSampleRate, sysCfg.fftN, sysCfg.window)) {
        Serial.println("ERROR: fallo al inicializar esp-dsp FFT.");
        while (true) delay(1000);
    }

    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.setClock(100000);
    Wire.setTimeOut(10);
    adsAvailable = adsWriteRegister(0x01, 0xC283);

    BaseType_t okFft = xTaskCreatePinnedToCore(
        fftTask, "fft", 8192, nullptr, 3, &fftTaskHandle, 1);
    if (okFft != pdPASS) {
        Serial.println("ERROR: no se pudo crear fftTask.");
        while (true) delay(1000);
    }

    startAudio();
    printHelp();
    Serial.printf("ADS1115: %s | I2S: %lu Hz | FFT: N=%u, hop=%u, df=%.3f Hz, win=%s\n",
                  adsAvailable ? "OK (0x48)" : "No detectado",
                  (unsigned long)dsp::kSampleRate,
                  (unsigned)sysCfg.fftN,
                  (unsigned)sysCfg.hopSamples,
                  float(dsp::kSampleRate) / float(sysCfg.fftN),
                  dsp::windowName(sysCfg.window));
}

void loop() {
    pollSerial();
    updatePot();

    if (recFinished) {
        recFinished = false;
        dumpRecordedSpectrogram();
    }

    static uint32_t lastSeq = 0;
    static Snapshot snap;
    bool hasNew = false;

    portENTER_CRITICAL(&snapMux);
    if (latestSnapshot.seq != lastSeq) {
        snap = latestSnapshot;
        lastSeq = latestSnapshot.seq;
        hasNew = true;
    }
    portEXIT_CRITICAL(&snapMux);

    if (hasNew) {
        emitRealtimeView(snap, readConfig());
    }

    delay(1);
}
