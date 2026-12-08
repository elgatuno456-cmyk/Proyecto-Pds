#ifndef PROYECTO_SPECTRUM_DSP_H
#define PROYECTO_SPECTRUM_DSP_H

#include <Arduino.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "esp_dsp.h"
#include "esp_timer.h"

namespace dsp {

constexpr size_t kMaxFftN = 1024;
constexpr size_t kMaxBins = (kMaxFftN / 2) + 1;
constexpr float kMinDbFloor = -100.0f;
constexpr float kMinToneSearchHz = 60.0f;

enum class WindowType {
    Rect = 0,
    Hann = 1,
    Hamming = 2
};

inline const char *windowName(WindowType w) {
    switch (w) {
        case WindowType::Rect: return "rect";
        case WindowType::Hann: return "hann";
        case WindowType::Hamming: return "hamm";
    }
    return "hann";
}

enum class SignalState {
    Silence = 0,
    Tone = 1,
    Event = 2,
    Broadband = 3
};

inline const char *signalStateName(SignalState s) {
    switch (s) {
        case SignalState::Silence: return "SILENCIO";
        case SignalState::Tone: return "TONO";
        case SignalState::Event: return "EVENTO";
        case SignalState::Broadband: return "RUIDO/VOZ";
    }
    return "SILENCIO";
}

struct AnalysisResult {
    size_t fftN = 1024;
    WindowType window = WindowType::Hann;
    float dfHz = 15.625f;
    float rmsDb = kMinDbFloor;
    float peakMag = 0.0f;
    float peakDb = kMinDbFloor;
    size_t peakBin = 0;
    float binFreqHz = 0.0f;
    float interpFreqHz = 0.0f;
    float tonalityDb = 0.0f;
    float spectralFlux = 0.0f;
    int midiNote = -1;
    float centsError = 0.0f;
    char noteName[8] = "---";
    SignalState state = SignalState::Silence;
    bool onsetFlag = false;
    uint32_t winUs = 0;
    uint32_t fftUs = 0;
    uint32_t magUs = 0;
    uint32_t totalUs = 0;
};

inline void freqToNote(float freqHz, int &midiOut, float &centsOut, char *nameOut, size_t nameSize) {
    static const char *kNoteNames[12] = {
        "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"
    };
    if (!(freqHz > 20.0f) || !isfinite(freqHz)) {
        midiOut = -1;
        centsOut = 0.0f;
        snprintf(nameOut, nameSize, "---");
        return;
    }
    const float midiFloat = 69.0f + 12.0f * log2f(freqHz / 440.0f);
    const int midi = int(lroundf(midiFloat));
    if (midi < 0 || midi > 127) {
        midiOut = -1;
        centsOut = 0.0f;
        snprintf(nameOut, nameSize, "---");
        return;
    }
    midiOut = midi;
    centsOut = (midiFloat - float(midi)) * 100.0f;
    const int noteIdx = midi % 12;
    const int octave = (midi / 12) - 1;
    snprintf(nameOut, nameSize, "%s%d", kNoteNames[noteIdx], octave);
}

class SpectrumAnalyzer {
public:
    SpectrumAnalyzer()
        : sampleRate_(16000),
          fftN_(1024),
          windowType_(WindowType::Hann),
          coherentGain_(0.5f),
          gateDb_(-52.0f),
          fluxBaseline_(0.0f),
          cooldownFrames_(0),
          initialized_(false) {
        memset(prevMag_, 0, sizeof(prevMag_));
    }

    bool begin(uint32_t sampleRate, size_t fftN, WindowType winType) {
        sampleRate_ = sampleRate;
        if (!initialized_) {
            const esp_err_t err = dsps_fft2r_init_fc32(nullptr, CONFIG_DSP_MAX_FFT_SIZE);
            if (err != ESP_OK && err != ESP_ERR_DSP_REINITIALIZED) {
                return false;
            }
            initialized_ = true;
        }
        configure(fftN, winType);
        return true;
    }

    void configure(size_t fftN, WindowType winType) {
        if (fftN != 256 && fftN != 512 && fftN != 1024) {
            fftN = 1024;
        }
        const bool sizeChanged = (fftN != fftN_);
        fftN_ = fftN;
        windowType_ = winType;
        buildWindow(winType, fftN_);
        if (sizeChanged) {
            memset(prevMag_, 0, sizeof(prevMag_));
            fluxBaseline_ = 0.0f;
            cooldownFrames_ = 0;
        }
    }

    void setGateDb(float gateDb) {
        if (gateDb < -85.0f) gateDb = -85.0f;
        if (gateDb > -10.0f) gateDb = -10.0f;
        gateDb_ = gateDb;
    }

    float gateDb() const { return gateDb_; }
    size_t fftN() const { return fftN_; }
    size_t numBins() const { return (fftN_ / 2) + 1; }
    WindowType windowType() const { return windowType_; }
    float coherentGain() const { return coherentGain_; }
    float deltaF() const { return float(sampleRate_) / float(fftN_); }
    const float *windowCoeffs() const { return window_; }
    const float *magnitude() const { return mag_; }
    const float *magnitudeDb() const { return magDb_; }

    AnalysisResult analyze(const float *samples, bool removeDc = true, bool updateTracking = true) {
        AnalysisResult res;
        res.fftN = fftN_;
        res.window = windowType_;
        res.dfHz = deltaF();

        const int64_t t0 = esp_timer_get_time();

        // 1. Calculo opcional de offset DC y RMS en el dominio del tiempo.
        double sum = 0.0;
        for (size_t i = 0; i < fftN_; ++i) {
            sum += double(samples[i]);
        }
        const float dc = removeDc ? float(sum / double(fftN_)) : 0.0f;

        double sumSq = 0.0;
        for (size_t i = 0; i < fftN_; ++i) {
            const float centered = samples[i] - dc;
            timeBuf_[i] = centered;
            sumSq += double(centered) * double(centered);
        }
        const float rms = sqrtf(float(sumSq / double(fftN_)));
        res.rmsDb = fmaxf(kMinDbFloor, 20.0f * log10f(fmaxf(rms, 1e-5f)));

        // 2. Ventaneo vectorial con esp-dsp y empaquetado complejo (Im = 0).
        dsps_mul_f32(timeBuf_, window_, winBuf_, int(fftN_), 1, 1, 1);
        for (size_t i = 0; i < fftN_; ++i) {
            fftBuf_[2 * i] = winBuf_[i];
            fftBuf_[2 * i + 1] = 0.0f;
        }
        const int64_t t1 = esp_timer_get_time();

        // 3. FFT radix-2 y bit-reversal usando esp-dsp.
        dsps_fft2r_fc32(fftBuf_, int(fftN_));
        dsps_bit_rev_fc32(fftBuf_, int(fftN_));
        const int64_t t2 = esp_timer_get_time();

        // 4. Espectro de magnitud unilateral normalizado por N y ganancia coherente.
        const size_t bins = numBins();
        const float normBase = 1.0f / (float(fftN_) * coherentGain_);
        const size_t kMin = size_t(ceilf(kMinToneSearchHz / res.dfHz));
        const size_t kSearchStart = (kMin < 1) ? 1 : kMin;

        float peakMag = 0.0f;
        size_t peakBin = kSearchStart;
        double sumPower = 0.0;
        size_t powerCount = 0;
        float flux = 0.0f;

        for (size_t k = 0; k < bins; ++k) {
            const float re = fftBuf_[2 * k];
            const float im = fftBuf_[2 * k + 1];
            const float raw = sqrtf(re * re + im * im);
            const float scale = (k == 0 || k == bins - 1) ? normBase : (2.0f * normBase);
            const float m = raw * scale;
            const float db = fmaxf(kMinDbFloor, 20.0f * log10f(fmaxf(m, 1e-5f)));
            mag_[k] = m;
            magDb_[k] = db;

            if (k >= kSearchStart && k < bins - 1) {
                sumPower += double(m) * double(m);
                ++powerCount;
                if (m > peakMag) {
                    peakMag = m;
                    peakBin = k;
                }
                const float diff = m - prevMag_[k];
                if (diff > 0.0f) {
                    flux += diff;
                }
            }
            if (updateTracking) {
                prevMag_[k] = m;
            }
        }

        res.peakMag = peakMag;
        res.peakBin = peakBin;
        res.peakDb = magDb_[peakBin];
        res.binFreqHz = float(peakBin) * res.dfHz;
        res.spectralFlux = flux;

        const float meanPower = (powerCount > 0) ? float(sumPower / double(powerCount)) : 1e-12f;
        const float peakPower = peakMag * peakMag;
        res.tonalityDb = 10.0f * log10f(fmaxf(peakPower, 1e-12f) / fmaxf(meanPower, 1e-12f));

        // 5. Interpolacion parabolica en escala logaritmica para precision sub-bin.
        float delta = 0.0f;
        if (peakBin > kSearchStart && peakBin + 1 < bins) {
            const float yL = magDb_[peakBin - 1];
            const float yC = magDb_[peakBin];
            const float yR = magDb_[peakBin + 1];
            const float denom = yL - 2.0f * yC + yR;
            if (denom < -1e-6f) {
                delta = 0.5f * (yL - yR) / denom;
                if (delta > 0.5f) delta = 0.5f;
                if (delta < -0.5f) delta = -0.5f;
            }
        }
        res.interpFreqHz = (float(peakBin) + delta) * res.dfHz;

        // 6. Clasificacion de estado: Silencio / Evento sonoro / Tono+Nota / Ruido.
        if (res.rmsDb < gateDb_) {
            res.state = SignalState::Silence;
            res.onsetFlag = false;
            if (updateTracking) {
                fluxBaseline_ *= 0.95f;
                if (cooldownFrames_ > 0) --cooldownFrames_;
            }
        } else {
            bool isOnset = false;
            if (updateTracking) {
                const float thresh = fmaxf(0.015f, 3.2f * fluxBaseline_);
                if (cooldownFrames_ == 0 && flux > thresh && res.rmsDb > gateDb_ + 6.0f) {
                    isOnset = true;
                    cooldownFrames_ = 7;  // ~112 ms con hop=256 a 16 kHz.
                } else {
                    fluxBaseline_ = 0.88f * fluxBaseline_ + 0.12f * flux;
                    if (cooldownFrames_ > 0) --cooldownFrames_;
                }
            }
            res.onsetFlag = isOnset;
            if (isOnset) {
                res.state = SignalState::Event;
            } else if (res.tonalityDb >= 11.0f) {
                res.state = SignalState::Tone;
                freqToNote(res.interpFreqHz, res.midiNote, res.centsError,
                           res.noteName, sizeof(res.noteName));
            } else {
                res.state = SignalState::Broadband;
            }
        }

        const int64_t t3 = esp_timer_get_time();
        res.winUs = uint32_t(t1 - t0);
        res.fftUs = uint32_t(t2 - t1);
        res.magUs = uint32_t(t3 - t2);
        res.totalUs = uint32_t(t3 - t0);
        return res;
    }

private:
    void buildWindow(WindowType w, size_t n) {
        if (w == WindowType::Hann) {
            dsps_wind_hann_f32(window_, int(n));
        } else if (w == WindowType::Hamming) {
            const float denom = float(n - 1);
            for (size_t i = 0; i < n; ++i) {
                window_[i] = 0.54f - 0.46f * cosf(2.0f * float(M_PI) * float(i) / denom);
            }
        } else {
            for (size_t i = 0; i < n; ++i) {
                window_[i] = 1.0f;
            }
        }
        double sumW = 0.0;
        for (size_t i = 0; i < n; ++i) {
            sumW += double(window_[i]);
        }
        coherentGain_ = float(sumW / double(n));
        if (coherentGain_ < 1e-6f) coherentGain_ = 1.0f;
    }

    uint32_t sampleRate_;
    size_t fftN_;
    WindowType windowType_;
    float coherentGain_;
    float gateDb_;
    float fluxBaseline_;
    uint32_t cooldownFrames_;
    bool initialized_;

    alignas(16) float timeBuf_[kMaxFftN];
    alignas(16) float window_[kMaxFftN];
    alignas(16) float winBuf_[kMaxFftN];
    alignas(16) float fftBuf_[2 * kMaxFftN];
    float mag_[kMaxBins];
    float magDb_[kMaxBins];
    float prevMag_[kMaxBins];
};

enum class SourceMode {
    Mic = 0,
    Sine = 1,
    DualTone = 2,
    Chirp = 3,
    Scale = 4
};

inline const char *sourceModeName(SourceMode s) {
    switch (s) {
        case SourceMode::Mic: return "mic";
        case SourceMode::Sine: return "sin";
        case SourceMode::DualTone: return "dual";
        case SourceMode::Chirp: return "chirp";
        case SourceMode::Scale: return "scale";
    }
    return "mic";
}

class SynthGenerator {
public:
    SynthGenerator(uint32_t sampleRate = 16000)
        : sampleRate_(sampleRate),
          mode_(SourceMode::Mic),
          freq1_(1000.0f),
          freq2_(2500.0f),
          chirpStartHz_(200.0f),
          chirpEndHz_(3500.0f),
          chirpDurSec_(3.0f),
          amp_(0.35f),
          phase1_(0.0),
          phase2_(0.0),
          sampleCounter_(0) {}

    void reset() {
        phase1_ = 0.0;
        phase2_ = 0.0;
        sampleCounter_ = 0;
    }

    void setSine(float fHz) {
        mode_ = SourceMode::Sine;
        freq1_ = fHz;
    }

    void setDual(float f1Hz, float f2Hz) {
        mode_ = SourceMode::DualTone;
        freq1_ = f1Hz;
        freq2_ = f2Hz;
    }

    void setChirp(float f0Hz, float f1Hz, float durSec) {
        mode_ = SourceMode::Chirp;
        chirpStartHz_ = f0Hz;
        chirpEndHz_ = f1Hz;
        chirpDurSec_ = fmaxf(0.2f, durSec);
        sampleCounter_ = 0;
        phase1_ = 0.0;
    }

    void setScale() {
        mode_ = SourceMode::Scale;
        sampleCounter_ = 0;
        phase1_ = 0.0;
    }

    void setMic() { mode_ = SourceMode::Mic; }
    SourceMode mode() const { return mode_; }
    float freq1() const { return freq1_; }
    float freq2() const { return freq2_; }

    float nextSample() {
        constexpr double kTwoPi = 6.28318530717958647692;
        float out = 0.0f;
        switch (mode_) {
            case SourceMode::Mic:
                return 0.0f;
            case SourceMode::Sine: {
                out = amp_ * float(sin(phase1_));
                phase1_ += kTwoPi * double(freq1_) / double(sampleRate_);
                if (phase1_ >= kTwoPi) phase1_ -= kTwoPi;
                break;
            }
            case SourceMode::DualTone: {
                out = 0.7f * amp_ * float(sin(phase1_)) + 0.45f * amp_ * float(sin(phase2_));
                phase1_ += kTwoPi * double(freq1_) / double(sampleRate_);
                phase2_ += kTwoPi * double(freq2_) / double(sampleRate_);
                if (phase1_ >= kTwoPi) phase1_ -= kTwoPi;
                if (phase2_ >= kTwoPi) phase2_ -= kTwoPi;
                break;
            }
            case SourceMode::Chirp: {
                const uint32_t periodSamples = uint32_t(chirpDurSec_ * float(sampleRate_));
                const uint32_t idx = sampleCounter_ % periodSamples;
                const float frac = float(idx) / float(periodSamples);
                const float instFreq = chirpStartHz_ + (chirpEndHz_ - chirpStartHz_) * frac;
                out = amp_ * float(sin(phase1_));
                phase1_ += kTwoPi * double(instFreq) / double(sampleRate_);
                if (phase1_ >= kTwoPi) phase1_ -= kTwoPi;
                ++sampleCounter_;
                break;
            }
            case SourceMode::Scale: {
                static constexpr float kScaleHz[8] = {
                    261.6256f, 293.6648f, 329.6276f, 349.2282f,
                    391.9954f, 440.0000f, 493.8833f, 523.2511f
                };
                const uint32_t noteSamples = sampleRate_ * 35 / 100;  // 350 ms por nota.
                const uint32_t fadeSamples = sampleRate_ / 100;       // 10 ms fade.
                const uint32_t noteIdx = (sampleCounter_ / noteSamples) % 8;
                const uint32_t pos = sampleCounter_ % noteSamples;
                float env = 1.0f;
                if (pos < fadeSamples) {
                    env = float(pos) / float(fadeSamples);
                } else if (pos > noteSamples - fadeSamples) {
                    env = float(noteSamples - pos) / float(fadeSamples);
                }
                out = amp_ * env * float(sin(phase1_));
                phase1_ += kTwoPi * double(kScaleHz[noteIdx]) / double(sampleRate_);
                if (phase1_ >= kTwoPi) phase1_ -= kTwoPi;
                ++sampleCounter_;
                break;
            }
        }
        return out;
    }

private:
    uint32_t sampleRate_;
    SourceMode mode_;
    float freq1_;
    float freq2_;
    float chirpStartHz_;
    float chirpEndHz_;
    float chirpDurSec_;
    float amp_;
    double phase1_;
    double phase2_;
    uint32_t sampleCounter_;
};

}  // namespace dsp

#endif
