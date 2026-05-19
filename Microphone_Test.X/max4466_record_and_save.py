import serial
import wave
import numpy as np
import time
import os

SERIAL_PORT = 'COM4'
BAUD_RATE = 115200 

SAMPLE_RATE = 8000
DURATION = 1 
SAMPLES = SAMPLE_RATE * DURATION

WORDS = ["yes", "left","stop", "go", "one", "close", "off", "come"]
SAMPLES_PER_WORD = 20

OUTPUT_DIR = "recordings"

ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=2)

time.sleep(2)
print("Connected to AVR")

def record_sample(word, idx):

    print(f"\n[{word.upper()}] Recording sample {idx}/{SAMPLES_PER_WORD}...")
    my_input = input("Press ENTER to start recording...")
    while my_input.strip() != "": 
        my_input = input("Press ENTER to start recording...")

    # flush old garbage
    ser.reset_input_buffer()

    # tell AVR to start recording
    ser.write(b'R')

    # read EXACT amount
    raw = bytearray()

    while len(raw) < SAMPLES:
        chunk = ser.read(SAMPLES - len(raw))
        if not chunk:
            continue
        raw.extend(chunk)

    print(f"Received: {len(raw)} bytes")

    audio = np.frombuffer(raw, dtype=np.uint8).astype(np.float32)
    audio = audio - 128.0

    # normalize
    max_val = np.max(np.abs(audio)) + 1e-6
    audio = audio / max_val

    audio_int16 = (audio * 32767).astype(np.int16)

    os.makedirs(f"{OUTPUT_DIR}/{word.upper()}", exist_ok=True)

    filename = f"{OUTPUT_DIR}/{word.upper()}/{word}-{idx}.wav"

    with wave.open(filename, "wb") as wav:
        wav.setnchannels(1)
        wav.setsampwidth(2)
        wav.setframerate(SAMPLE_RATE)
        wav.writeframes(audio_int16.tobytes())

    print(f"Saved: {filename}")


for word in WORDS:
    print("\n==============================")
    print("WORD:", word.upper())
    print("==============================")

    for i in range(1, SAMPLES_PER_WORD + 1):
        record_sample(word, i)

print("DONE ALL RECORDINGS")
ser.close()