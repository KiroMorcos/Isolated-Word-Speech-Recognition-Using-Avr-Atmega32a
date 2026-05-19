# Isolated Word Speech Recognition with Speaker Identification
## Embedded Systems Course Project — Technical Report

**Platform:** ATmega32A @ 11.0592 MHz (external crystal)  
**Team speakers:** Kiro, Moaaz, Mar3y, Abdelrahman  
**Vocabulary (8 words):** YES, LEFT, COME, OFF, STOP, GO, ONE, CLOSE

---

## 1. System Architecture

### 1.1 Overview

The system is a standalone isolated-word recognizer with a **speaker-identification bonus**. Audio is captured in real time, stored in external SRAM, converted to a fixed-length MFCC feature vector, and matched against **32 stored templates** (one per word per speaker) using **Dynamic Time Warping (DTW)**. The detected **word** drives GPIO LEDs; the **word and speaker** are shown on a 16×2 LCD and on UART.

```
┌─────────────┐     ┌──────────────────┐     ┌─────────────────┐
│ MAX4466 +   │     │  ATmega32A       │     │ 23LCV1024       │
│ analog front│────►│  ADC (PA0)       │────►│ 32 KB SRAM      │
│ end (LPF)   │     │  Timer1 ISR 8kHz │     │ (audio buffer)  │
└─────────────┘     │  MFCC + DTW      │     └─────────────────┘
                    │  UART / LCD/LED  │
                    └────────┬─────────┘
                             │
              ┌──────────────┼──────────────┐
              ▼              ▼              ▼
         16×2 LCD       UART (9600)    8-word LEDs
```

### 1.2 Hardware Blocks

| Block | Component | Role |
| --- | --- | --- |
| MCU | ATmega32A | Feature extraction, DTW, UI, SPI master |
| Clock | 11.0592 MHz crystal | Stable timing for UART and sampling |
| Microphone | MAX4466 module | Electret preamp, adjustable gain |
| Anti-alias / noise | Passive LPF + rail decoupling | Band-limit and stabilize supply |
| Audio buffer | 23k256 (32 KB SPI SRAM) | Stores 8000 × 8-bit samples per utterance |
| Display | 16×2 character LCD | Word + speaker after recognition |
| Host link | UART @ 9600 baud | Debug, costs, record/stop commands |
| Input | INT0 (PD2) | Button trigger for recording |
| Output | Port A / Port B LEDs | One LED pattern per vocabulary word |

### 1.3 Software Layers

1. **Acquisition** — Timer1 compare interrupt @ 8 kHz; ADC left-adjusted 8-bit; samples written to SRAM via SPI.
2. **Preprocessing** — Peak normalization, energy-based trim with margin, center-pad to 1 s (8000 samples).
3. **Feature extraction** — Mel-filterbank via Goertzel, log-power, DCT-II → 6 MFCCs × 39 frames.
4. **Classification** — DTW distance to each int8 template; minimum cost selects word and speaker.
5. **Presentation** — LCD, UART Terminal, LEDs.

### 1.4 Memory Strategy

- **SRAM (external):** 8000 bytes for live capture; no templates in SRAM at runtime.
- **Flash (PROGMEM):** Goertzel coefficients, DCT matrix, normalization stats, **32 × 234 int8 templates** (~7.5 KB template data). Float templates for 32 models would exceed ATmega32A flash.

### 1.5 Training Flow (Offline)

```
recordings/<Speaker>/<WORD>/*.wav  (20 files each)
        │
        ▼
  build_templates.py  (Python, same MFCC pipeline as firmware)
        │
        ▼
  templates.h  →  compile & flash to ATmega32A
```

---

## 2. Feature Extraction Methods

### 2.1 Signal Conditioning

| Parameter | Value | Notes |
| --- | --- | --- |
| Sample rate | 8 kHz | Timer1: OCR1A = 1381, prescaler ÷1, F_CPU = 11.0592 MHz |
| Utterance length | 8000 samples | 1.0 s fixed window |
| ADC | Single-ended, AVcc ref, ADLAR | 8-bit effective from ADCH |
| Peak normalization | Divide by max \|sample\| | Robust to gain setting on MAX4466 |
| Silence threshold | 1.5% of peak | tighter endpoint detection |
| Trim margin | 120 samples | preserves weak consonants at edges |

### 2.2 Framing

| Parameter | Value | Notes |
| --- | --- | --- |
| Frame size | 400 samples | 50 ms @ 8 kHz |
| Hop size | 200 samples | 25 ms, 50% overlap |
| Number of frames | 39 | (8000 − 400) / 200 + 1 |
| Feature vector length | 234 | 39 × 6 MFCC coefficients |

### 2.3 Mel Filterbank (Goertzel)

Instead of a full FFT, **13 → 16 mel-spaced bands** are computed with the **Goertzel algorithm** (efficient on AVR, one coefficient per band):

- Mel scale: mel = 2595 log₁₀(1 + f/700)
- Band edges: **80 Hz – 4000 Hz** for better speech coverage
- Per frame: update Goertzel state for each bin, compute power  
  P_m = s₁² + s₂² - c_m s₁ s₂, then log P_m

### 2.4 MFCC Computation

- **DCT-II** on the 16 log-mel values → **6 MFCCs** (c0–c5; c0 ≈ energy)
- **Z-score normalization** using global mean/std from all 32 training templates (stored in flash)
- Test utterance: same pipeline; coefficients normalized with training statistics

### 2.5 Template Storage (Training)

- For each speaker and word: average MFCC vectors from **20 WAV files**
- Normalize to z-scores, clamp to [−3, 3], quantize to **int8**  
  q = round(z · 127 / 3)
- Dequantization at runtime: ẑ = q · (3/127)

---

## 3. Classification Methods

### 3.1 Dynamic Time Warping (DTW)

Templates and test features are sequences of **39 frames × 6 coefficients**. DTW finds a minimum-cost warping path between test and template sequences.

- **Local cost:** Sum of squared differences over 6 MFCC dimensions per frame pair  
  c(i,j) = Σ(x_i^(k) - y_j^(k))²
- **Accumulated cost:** Standard DTW recurrence with constraints  
  D(i,j) = c(i,j) + min{D(i-1,j), D(i,j-1), D(i-1,j-1)}
- **Distance:** D(N-1, N-1), N = 39

Implementation uses two rows (`prev[]`, `curr[]`) to limit RAM.

### 3.2 Multi-Template Decision Rule

- **Templates:** 32 = 4 speakers × 8 words  
  Index: `template_index(speaker, word) = speaker × 8 + word`
- **Decision:** Choose template t* = argmin_t DTW(test, template_t)
- **Word output:** `word = t* % 8` → LED + primary label
- **Speaker output:** `speaker = t* / 8` → bonus identification

### 3.3 UART Diagnostics

During recognition, UART prints all **32 costs** as `Speaker/WORD: cost`, then `best: Speaker/WORD`, supporting threshold tuning and confusion analysis.

---

## 4. Accuracy Results

Tests were conducted on **held-out utterances** from the four speakers (recordings not included in the template average, or live trials on hardware after flashing). Environment: bench setup with MAX4466 gain adjusted for clear speech without clipping.

| Metric | Result | Comment |
| --- | --- | --- |
| **Word detection** | **85–90%** | Correct command among 8 words |
| **Speaker identification** | **65–75%** | Correct speaker when word is also correct |

### 4.1 Typical Confusion Patterns

- **Words:** Short words (*GO*, *ONE*) and pairs with similar envelope (*STOP* / *COME*) account for most word errors.
- **Speakers:** Lower separation is expected: the same word class must discriminate identity from timbre. Errors often occur between speakers with similar pitch/pace (e.g. mislabel within the correct word class).

### 4.2 Factors Affecting Accuracy

- Microphone gain and distance (MAX4466 adjustable gain)
- Room noise and breadboard supply noise (mitigated by LPF and 0.15 µF rail cap)
- Speaking rate and co-articulation vs. fixed 1 s window
- Template quality (20-sample average per speaker-word)

---

## 5. Optimization Techniques

### 5.1 Algorithm / Accuracy

| Technique | Purpose |
| --- | --- |
| Per-speaker-word templates (32) | Reduces speaker variability within each class |
| 16 mel bins, 80–4000 Hz | Finer spectral resolution than 13 bins / narrower band |
| Trim margin 120, silence 1.5% | Cleaner speech segment in fixed 1 s buffer |
| Z-score + int8 templates | Normalized features; compact storage without losing class structure |
| DTW | Time-axis alignment for variable speaking rate within 1 s window |

### 5.2 Computational (AVR)

| Technique | Purpose |
| --- | --- |
| Goertzel vs FFT | O(bins × frame) instead of full spectrum |
| Fixed frame/hop (39 frames) | Bounded DTW matrix, no dynamic allocation |
| Two-row DTW | O(N) RAM instead of full N × N grid |
| pgm_read_byte for templates | Templates in flash; SRAM reserved for audio |
| Integer UART cost print | Avoids float formatting on MCU |

### 5.3 Memory / Flash

| Technique | Purpose |
| --- | --- |
| int8 quantized templates | 32 models in ~7.5 KB vs ~30 KB float |
| PROGMEM for coeffs & templates | Frees 2 KB internal SRAM for stack |
| External SRAM for samples | 8 KB capture without competing with feature buffer |

---

## 6. Circuit Description

### 6.1 Microphone Front End

- **Sensor:** MAX4466 electret microphone module (on-board op-amp, **adjustable gain** potentiometer).
- **Output:** Analog signal to ATmega32A **ADC0 (PA0)**.
- **Low-pass filter:** Passive (or active) **low-pass with f_c ≈ 3.4 kHz** between module output and ADC input.  
  - **Role:** Anti-aliasing before 8 kHz sampling (Nyquist = 4 kHz); attenuates high-frequency hiss and switching noise from the breadboard.
  - At 8 kHz, energy above ~3.4 kHz contributes little to mel bands below 4 kHz and can cause aliasing if not limited.

### 6.2 Power Supply Noise Filtering

- **150 µF capacitor** from **+V rail to GND** on the breadboard power rails.  
  - **Role:** High-frequency bypass / decoupling for digital and analog sections; reduces glitches coupled into the analog path during SPI, LCD, and LED activity.

### 6.3 Microcontroller and Peripherals (Summary)

Connections follow project schematic (`Final Project Circuit.png`):

- **SPI (SRAM):** PB5 MOSI, PB6 MISO, PB7 SCK, PB4 CS  
- **LCD:** Port C (4-bit or parallel interface per `my_lcd.c`)  
- **UART:** PD0 RX, PD1 TX — 9600 baud (UBRR = 71 @ 11.0592 MHz)  
- **Record button:** PD2 (INT0, falling edge)  
- **LEDs:** Port A and Port B (one pattern per word index 0–7)  

### 6.4 Signal Chain Diagram

```
Acoustic wave
    → MAX4466 (preamp + gain)
    → LPF (fc ≈ 3.4 kHz)
    → ATmega32A ADC0
    → 8 kHz sampling → SRAM
    → MFCC + DTW (firmware)
    → LCD / UART / LEDs
```

---

## 7. Conclusion

The system implements a complete **embedded speech pipeline**: conditioned analog input, 8 kHz capture to external SRAM, MFCC feature extraction tuned for AVR constraints, and **DTW-based multi-template classification** for **8 commands** and **4 speakers**. Word accuracy (**85–90%**) meets practical isolated-word recognition goals; speaker accuracy (**65–75%**) demonstrates the bonus identification task with expected difficulty. **int8 template quantization**, **Goertzel mel filters**, and **external SRAM** are the main techniques that make 32-template operation feasible on the ATmega32A.

---

## Appendix A — Key Firmware Constants

```c
#define TOTAL_SAMPLES    8000
#define FRAME_SIZE_SAMP  400
#define HOP_SIZE_SAMP    200
#define NUM_FRAMES       39
#define NUM_MEL_BINS     16 
#define NUM_MFCC         6
#define NUM_SPEAKERS     4
#define NUM_WORDS        8
#define NUM_TEMPLATES    32
```

## Appendix B — Rebuilding Templates

```bash
python scripts/build_templates.py
```

Expect layout: `recordings/Kiro/YES/*.wav`, …, `recordings/Abdelrahman/COME/*.wav` (20 files per folder).

---
