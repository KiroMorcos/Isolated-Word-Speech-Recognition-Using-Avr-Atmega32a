#!/usr/bin/env python3

from __future__ import annotations

import math
import wave
from pathlib import Path

import numpy as np

SAMPLE_RATE = 8000
TOTAL_SAMPLES = 8000
FRAME_SIZE = 400  
HOP_SIZE = 200  
NUM_FRAMES = (TOTAL_SAMPLES - FRAME_SIZE) // HOP_SIZE + 1
NUM_MEL_BINS = 16  
NUM_MFCC = 6  
FEATURES_PER_FRAME = NUM_MFCC
FEATURE_VEC_LEN = NUM_FRAMES * NUM_MFCC
TRIM_MARGIN = 120
SILENCE_THRESH = 0.015
# Mel filterbank Hz range (wider band often helps isolated words)
MEL_LO_HZ, MEL_HI_HZ = 80.0, 4000.0
Z_CLAMP = 3.0

SPEAKER_ORDER = ["Kiro", "Moaaz", "Mar3y", "Abdo"]
WORD_ORDER = ["YES", "LEFT", "STOP", "GO", "ONE", "CLOSE", "OFF", "COME"]
NUM_SPEAKERS = len(SPEAKER_ORDER)
NUM_WORDS = len(WORD_ORDER)
NUM_TEMPLATES = NUM_SPEAKERS * NUM_WORDS


def hz_to_mel(hz: np.ndarray | float) -> np.ndarray | float:
    return 2595.0 * np.log10(1.0 + np.asarray(hz) / 700.0)


mel_lo = hz_to_mel(MEL_LO_HZ)
mel_hi = hz_to_mel(MEL_HI_HZ)
mel_pts = np.linspace(float(mel_lo), float(mel_hi), NUM_MEL_BINS)
MEL_CENTER_HZ = 700.0 * (np.power(10.0, mel_pts / 2595.0) - 1.0)
GOERTZEL_COEFFS = 2.0 * np.cos(2.0 * np.pi * MEL_CENTER_HZ / SAMPLE_RATE)

DCT_MATRIX = np.zeros((NUM_MFCC, NUM_MEL_BINS))
for i in range(NUM_MFCC):
    for j in range(NUM_MEL_BINS):
        if i == 0:
            DCT_MATRIX[i, j] = math.sqrt(1.0 / NUM_MEL_BINS)
        else:
            DCT_MATRIX[i, j] = math.sqrt(2.0 / NUM_MEL_BINS) * math.cos(
                math.pi * i * (j + 0.5) / NUM_MEL_BINS
            )


def read_wav_file(filepath: Path) -> np.ndarray:
    with wave.open(str(filepath), "rb") as wf:
        sw = wf.getsampwidth()
        nch = wf.getnchannels()
        fr = wf.getframerate()
        raw = wf.readframes(wf.getnframes())
    if sw == 1:
        samples = np.frombuffer(raw, dtype=np.uint8).astype(np.float64)
        samples = (samples - 128.0) / 128.0
    elif sw == 2:
        samples = np.frombuffer(raw, dtype="<i2").astype(np.float64)
        samples = samples / 32768.0
    else:
        raise ValueError(f"Unsupported sample width: {sw}")
    if nch == 2:
        samples = samples[::2]
    if fr != SAMPLE_RATE:
        x_old = np.linspace(0.0, 1.0, len(samples))
        x_new = np.linspace(0.0, 1.0, int(len(samples) * SAMPLE_RATE / fr))
        samples = np.interp(x_new, x_old, samples)
    return samples


def preprocess(samples: np.ndarray) -> np.ndarray:
    peak = float(np.max(np.abs(samples)))
    if peak > 0:
        samples = samples / peak
    above = np.where(np.abs(samples) > SILENCE_THRESH)[0]
    if len(above) > 0:
        start = max(0, int(above[0]) - TRIM_MARGIN)
        end = min(len(samples), int(above[-1]) + TRIM_MARGIN)
        samples = samples[start:end]
    if len(samples) < TOTAL_SAMPLES:
        pad_total = TOTAL_SAMPLES - len(samples)
        pad_left = pad_total // 2
        samples = np.pad(samples, (pad_left, pad_total - pad_left), mode="constant")
    elif len(samples) > TOTAL_SAMPLES:
        excess = len(samples) - TOTAL_SAMPLES
        samples = samples[excess // 2 : excess // 2 + TOTAL_SAMPLES]
    return samples


def extract_features(samples: np.ndarray) -> np.ndarray:
    fv = np.zeros(FEATURE_VEC_LEN)
    for fr in range(NUM_FRAMES):
        start = fr * HOP_SIZE
        frame = samples[start : start + FRAME_SIZE]
        s1 = np.zeros(NUM_MEL_BINS)
        s2 = np.zeros(NUM_MEL_BINS)
        for n in range(FRAME_SIZE):
            s0 = frame[n] + GOERTZEL_COEFFS * s1 - s2
            s2 = s1.copy()
            s1 = s0.copy()
        power = s1 * s1 + s2 * s2 - GOERTZEL_COEFFS * s1 * s2
        power = np.maximum(power, 1e-10)
        log_mel = np.log(power)
        mfcc = DCT_MATRIX @ log_mel
        idx = fr * NUM_MFCC
        fv[idx : idx + NUM_MFCC] = mfcc
    return fv


def find_speaker_dir(recordings: Path, speaker: str) -> Path | None:
    if not recordings.is_dir():
        return None
    want = speaker.lower()
    for p in recordings.iterdir():
        if p.is_dir() and p.name.lower() == want:
            return p
    return None


def find_word_dir(speaker_dir: Path, word: str) -> Path | None:
    want = word.lower()
    for p in speaker_dir.iterdir():
        if p.is_dir() and p.name.lower() == want:
            return p
    return None


def collect_wavs(recordings: Path, speaker: str, word: str) -> list[Path]:
    sp = find_speaker_dir(recordings, speaker)
    if sp is None:
        return []
    wd = find_word_dir(sp, word)
    if wd is None:
        return []
    out = sorted(wd.glob("*.wav"))
    return list(dict.fromkeys(out))


def quantize_z(fv: np.ndarray) -> np.ndarray:
    q = np.round(np.clip(fv, -Z_CLAMP, Z_CLAMP) * (127.0 / Z_CLAMP))
    return np.clip(q, -127, 127).astype(np.int8)


def generate_header(
    q_templates: np.ndarray,
    word_list: list[str],
    speaker_list: list[str],
    norm_stats: dict,
    output_path: Path,
) -> None:
    max_word_len = max(len(w) for w in word_list) + 1
    max_spk_len = max(len(s) for s in speaker_list) + 1
    with open(output_path, "w", encoding="utf-8") as f:
        f.write("#ifndef TEMPLATES_H\n#define TEMPLATES_H\n\n")
        f.write("#include <avr/pgmspace.h>\n\n")
        f.write(f"#define NUM_SPEAKERS       {len(speaker_list)}\n")
        f.write(f"#define NUM_WORDS          {len(word_list)}\n")
        f.write(f"#define NUM_TEMPLATES      {NUM_TEMPLATES}\n")
        f.write(f"#define NUM_FRAMES         {NUM_FRAMES}\n")
        f.write(f"#define NUM_MEL_BINS       {NUM_MEL_BINS}\n")
        f.write(f"#define NUM_MFCC           {NUM_MFCC}\n")
        f.write(f"#define FEATURES_PER_FRAME {NUM_MFCC}\n")
        f.write(f"#define FEATURE_VEC_LEN    {FEATURE_VEC_LEN}\n")
        f.write(f"#define FRAME_SIZE_SAMP    {FRAME_SIZE}\n")
        f.write(f"#define HOP_SIZE_SAMP      {HOP_SIZE}\n")
        f.write(f"#define TEMPLATE_Z_CLAMP   {Z_CLAMP:.1f}f\n")
        f.write(f"#define TEMPLATE_Z_SCALE   ({Z_CLAMP:.6f}f / 127.0f)\n\n")
        f.write("#define template_index(speaker, word) ")
        f.write("((uint8_t)((speaker) * NUM_WORDS + (word)))\n\n")

        f.write("/* Goertzel coefficients: 2*cos(2*pi*f/fs) for mel-spaced frequencies */\n")
        f.write("const float goertzel_coeffs[NUM_MEL_BINS] PROGMEM = {\n   ")
        for m in range(NUM_MEL_BINS):
            f.write(f" {float(GOERTZEL_COEFFS[m]):.8f}f")
            if m < NUM_MEL_BINS - 1:
                f.write(",")
        f.write("\n};\n\n")

        f.write("/* DCT-II matrix (NUM_MFCC x NUM_MEL_BINS) */\n")
        f.write(f"const float dct_matrix[NUM_MFCC][NUM_MEL_BINS] PROGMEM = {{\n")
        for i in range(NUM_MFCC):
            f.write("    {")
            for j in range(NUM_MEL_BINS):
                f.write(f" {float(DCT_MATRIX[i, j]):.8f}f")
                if j < NUM_MEL_BINS - 1:
                    f.write(",")
            f.write(" }")
            if i < NUM_MFCC - 1:
                f.write(",")
            f.write("\n")
        f.write("};\n\n")

        f.write("/* Z-score per MFCC coefficient (training set) */\n")
        f.write("const float norm_mean[NUM_MFCC] PROGMEM = {\n   ")
        for i in range(NUM_MFCC):
            f.write(f" {float(norm_stats['means'][i]):.8f}f")
            if i < NUM_MFCC - 1:
                f.write(",")
        f.write("\n};\n")
        f.write("const float norm_std[NUM_MFCC] PROGMEM = {\n   ")
        for i in range(NUM_MFCC):
            f.write(f" {float(norm_stats['stds'][i]):.8f}f")
            if i < NUM_MFCC - 1:
                f.write(",")
        f.write("\n};\n\n")

        f.write("/* int8 z-score templates: speaker-major, word-minor */\n")
        f.write(f"const int8_t templates[NUM_TEMPLATES][FEATURE_VEC_LEN] PROGMEM = {{\n")
        for t in range(NUM_TEMPLATES):
            sp = t // len(word_list)
            wd = t % len(word_list)
            f.write(f"    /* {speaker_list[sp]} / {word_list[wd]} */\n    {{")
            row = q_templates[t]
            for j in range(FEATURE_VEC_LEN):
                if j % 12 == 0 and j > 0:
                    f.write("\n     ")
                f.write(f" {int(row[j])}")
                if j < FEATURE_VEC_LEN - 1:
                    f.write(",")
            f.write(" }")
            if t < NUM_TEMPLATES - 1:
                f.write(",")
            f.write("\n")
        f.write("};\n\n")

        f.write(f"#define WORD_NAME_LEN {max_word_len}\n")
        f.write(f"const char word_names[NUM_WORDS][WORD_NAME_LEN] PROGMEM = {{\n")
        for w in word_list:
            f.write(f'    "{w}",\n')
        f.write("};\n\n")

        f.write(f"#define SPEAKER_NAME_LEN {max_spk_len}\n")
        f.write(f"const char speaker_names[NUM_SPEAKERS][SPEAKER_NAME_LEN] PROGMEM = {{\n")
        for s in speaker_list:
            f.write(f'    "{s}",\n')
        f.write("};\n\n#endif /* TEMPLATES_H */\n")


def main() -> None:
    root = Path(__file__).resolve().parents[1]
    recordings = root / "recordings"
    out = root / "SpeechProcessing.X" / "templates.h"

    float_templates = np.zeros((NUM_TEMPLATES, FEATURE_VEC_LEN))
    filled = np.zeros(NUM_TEMPLATES, dtype=bool)

    for si, speaker in enumerate(SPEAKER_ORDER):
        for wi, word in enumerate(WORD_ORDER):
            tidx = si * NUM_WORDS + wi
            paths = collect_wavs(recordings, speaker, word)
            if not paths:
                print(f"[WARN] No WAV for {speaker}/{word}")
                continue
            accum = np.zeros(FEATURE_VEC_LEN)
            count = 0
            for p in paths:
                try:
                    raw = read_wav_file(p)
                    proc = preprocess(raw)
                    fv = extract_features(proc)
                    accum += fv
                    count += 1
                    print(f"  {speaker}/{word}: {p.name}")
                except Exception as e:
                    print(f"  [SKIP] {p}: {e}")
            if count > 0:
                float_templates[tidx] = accum / count
                filled[tidx] = True
                print(f"  >> {speaker}/{word}: template from {count} file(s).")

    # Fill missing cells from word-average across speakers that have data
    for wi, word in enumerate(WORD_ORDER):
        have = [float_templates[si * NUM_WORDS + wi] for si in range(NUM_SPEAKERS) if filled[si * NUM_WORDS + wi]]
        if not have:
            continue
        word_avg = np.mean(np.stack(have, axis=0), axis=0)
        for si in range(NUM_SPEAKERS):
            tidx = si * NUM_WORDS + wi
            if not filled[tidx]:
                float_templates[tidx] = word_avg
                print(f"[FILL] {SPEAKER_ORDER[si]}/{word} <- word average")

    if not np.any(filled):
        raise SystemExit(
            "No recordings found. Place WAV files under recordings/<Speaker>/<WORD>/ and re-run."
        )

    means = np.zeros(NUM_MFCC)
    stds = np.zeros(NUM_MFCC)
    for i in range(NUM_MFCC):
        vals = float_templates[:, i::NUM_MFCC].flatten()
        means[i] = float(np.mean(vals))
        stds[i] = float(np.std(vals))
        if stds[i] < 1e-12:
            stds[i] = 1.0

    norm_float = np.copy(float_templates)
    for i in range(NUM_MFCC):
        norm_float[:, i::NUM_MFCC] = (float_templates[:, i::NUM_MFCC] - means[i]) / stds[i]

    q_templates = np.zeros((NUM_TEMPLATES, FEATURE_VEC_LEN), dtype=np.int8)
    for t in range(NUM_TEMPLATES):
        q_templates[t] = quantize_z(norm_float[t])

    norm_stats = {"means": means, "stds": stds}
    out.parent.mkdir(parents=True, exist_ok=True)
    generate_header(q_templates, WORD_ORDER, SPEAKER_ORDER, norm_stats, out)
    print(f"\n[OK] Wrote {out} ({out.stat().st_size} bytes)")
    print(
        f"     {NUM_TEMPLATES} templates, {FEATURE_VEC_LEN} coeffs/template (int8), "
        f"flash ~{NUM_TEMPLATES * FEATURE_VEC_LEN} B for template data"
    )


if __name__ == "__main__":
    main()
