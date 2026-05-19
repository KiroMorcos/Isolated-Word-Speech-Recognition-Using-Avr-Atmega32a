#define F_CPU 11059200UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <util/delay.h>

#include "my_lcd.h"
#include "templates.h"

/* --------- SPI / SRAM--------- */
#define SRAM_CS_DDR   DDRB
#define SRAM_CS_PORT  PORTB
#define SRAM_CS_BIT   PB4
#define SPI_DDR       DDRB
#define SPI_MOSI      PB5
#define SPI_MISO      PB6
#define SPI_SCK       PB7

#define SRAM_CMD_READ  0x03U
#define SRAM_CMD_WRITE 0x02U
#define SRAM_CMD_WRSR  0x01U

#define TOTAL_SAMPLES 8000U
#define TRIM_MARGIN   120U  
#define BTN_PIN       PD2

volatile uint8_t  g_trig_record = 0;
volatile uint8_t  g_recording_done = 0;
volatile uint16_t g_sample_count = 0;
volatile uint8_t  g_abort_capture = 0;
volatile uint8_t  g_capture_busy = 0;

static float test_feat[FEATURE_VEC_LEN];

/* ---------------- UART ---------------- */
static void uart_init(void) {
    UBRRH = 0;
    UBRRL = 71;
    UCSRA = 0;
    UCSRB = (1U << RXEN) | (1U << TXEN);
    UCSRC = (1U << URSEL) | (1U << UCSZ1) | (1U << UCSZ0);
}

static void uart_tx_byte(uint8_t b) {
    while (!(UCSRA & (1U << UDRE))) {
    }
    UDR = b;
}

static void uart_puts(const char *s) {
    while (*s) uart_tx_byte((uint8_t)*s++);
}

static void uart_print_u32(uint32_t v) {
    char buf[11];
    uint8_t i = 0;
    if (v == 0U) {
        uart_tx_byte('0');
        return;
    }
    while (v > 0U && i < sizeof(buf)) {
        buf[i++] = (char)('0' + (v % 10U));
        v /= 10U;
    }
    while (i > 0U) uart_tx_byte((uint8_t)buf[--i]);
}

static uint8_t uart_rx_ready(void) { return (UCSRA & (1U << RXC)) ? 1U : 0U; }

static uint8_t uart_rx_byte(void) { return (uint8_t)UDR; }

/* Cost as integer for UART (float DTW scaled) */
static void uart_print_cost(float d) {
    if (d < 0.0f) d = -d;
    if (d > 4.2949673e9f) {
        uart_puts("inf");
        return;
    }
    uart_print_u32((uint32_t)(d + 0.5f));
}

/* ---------------- SPI / SRAM ---------------- */
static void SPI_init(void) {
    SPI_DDR |= (1U << SPI_MOSI) | (1U << SPI_SCK);
    SPI_DDR &= (uint8_t) ~(1U << SPI_MISO);
    SRAM_CS_DDR |= (1U << SRAM_CS_BIT);
    SRAM_CS_PORT |= (1U << SRAM_CS_BIT);
    SPCR = (1U << SPE) | (1U << MSTR);
    SPSR &= (uint8_t) ~(1U << SPI2X);
}

static uint8_t SPI_transfer(uint8_t d) {
    SPDR = d;
    while (!(SPSR & (1U << SPIF))) {
    }
    return SPDR;
}

static void SRAM_init(void) {
    SRAM_CS_PORT &= (uint8_t) ~(1U << SRAM_CS_BIT);
    SPI_transfer(SRAM_CMD_WRSR);
    SPI_transfer(0x00);
    SRAM_CS_PORT |= (1U << SRAM_CS_BIT);
}

static void SRAM_write_byte(uint16_t addr, uint8_t data) {
    SRAM_CS_PORT &= (uint8_t) ~(1U << SRAM_CS_BIT);
    SPI_transfer(SRAM_CMD_WRITE);
    SPI_transfer((uint8_t)(addr >> 8));
    SPI_transfer((uint8_t)(addr & 0xFF));
    SPI_transfer(data);
    SRAM_CS_PORT |= (1U << SRAM_CS_BIT);
}

static uint8_t SRAM_read_byte(uint16_t addr) {
    SRAM_CS_PORT &= (uint8_t) ~(1U << SRAM_CS_BIT);
    SPI_transfer(SRAM_CMD_READ);
    SPI_transfer((uint8_t)(addr >> 8));
    SPI_transfer((uint8_t)(addr & 0xFF));
    uint8_t d = SPI_transfer(0x00);
    SRAM_CS_PORT |= (1U << SRAM_CS_BIT);
    return d;
}

static uint8_t SRAM_selftest(void) {
    uint8_t pat[] = {0x55, 0xAA, 0x00, 0xFF};
    uint16_t adr[] = {0, 100, 7999U, 16000U};
    for (uint8_t i = 0; i < 4; i++) {
        SRAM_write_byte(adr[i], pat[i]);
        if (SRAM_read_byte(adr[i]) != pat[i]) return 0U;
    }
    return 1U;
}

/* ---------------- ADC ---------------- */
static void ADC_init(void) {
    ADMUX = (1U << REFS0) | (1U << ADLAR);
    ADCSRA = (1U << ADEN) | (1U << ADPS2) | (1U << ADPS1);
}

/* ---------------- Timer1 ---------------- */
static void Timer1_init(void) {
    TCCR1A = 0;
    TCCR1B = (1U << WGM12);
    OCR1A = 1381;
    TCNT1 = 0;
    TIMSK |= (1U << OCIE1A);
}

static void Timer1_start(void) { TCNT1 = 0; TCCR1B |= (1U << CS10); }

static void Timer1_stop(void) { TCCR1B &= (uint8_t) ~((1U << CS12) | (1U << CS11) | (1U << CS10)); }

/* ---------------- INT0 (PD2) ---------------- */
static void INT0_init(void) {
    DDRD &= (uint8_t) ~(1U << PD2);
    PORTD |= (1U << PD2);
    MCUCR |= (1U << ISC01);
    MCUCR &= (uint8_t) ~(1U << ISC00);
    GICR |= (1U << INT0);
}

ISR(INT0_vect) {
    if (!g_capture_busy && !g_recording_done) g_trig_record = 1;
}

ISR(TIMER1_COMPA_vect) {
    if (g_abort_capture) {
        Timer1_stop();
        g_recording_done = 1;
        return;
    }
    uint8_t s = ADCH;
    SRAM_write_byte(g_sample_count, s);
    g_sample_count++;
    ADCSRA |= (1U << ADSC);
    if (g_sample_count >= TOTAL_SAMPLES) {
        Timer1_stop();
        g_recording_done = 1;
    }
}

/* ---------------- LEDs ---------------- */
static void leds_all_off(void) {
    PORTB |= (uint8_t)((1U << PB0) | (1U << PB1));
    PORTA |= (uint8_t)((1U << PA1) | (1U << PA2) | (1U << PA3) | (1U << PA4) | (1U << PA5) | (1U << PA6));
}

static void led_show_word(uint8_t w) {
  leds_all_off();
  if (w >= NUM_WORDS)
    return;
  switch (w) {
  case 0:
    PORTA &= (uint8_t)~(1U << PA2);
    break;
  case 1:
    PORTA &= (uint8_t)~(1U << PA1);
    break; 
  case 2:
    PORTA &= (uint8_t)~(1U << PA6);
    break; 
  case 3:
    PORTA &= (uint8_t)~(1U << PA4);
    break; 
  case 4:
    PORTA &= (uint8_t)~(1U << PA5);
    break; 
  case 5:
    PORTA &= (uint8_t)~(1U << PA3);
    break; 
  case 6:
    PORTB &= (uint8_t)~(1U << PB1);
    break; 
  case 7:
    PORTB &= (uint8_t)~(1U << PB0);
    break; 
  }
}

/* ---------------- MFCC ---------------- */
static float read_virtual(uint16_t v, uint16_t pad_left, uint16_t trim_start, uint16_t trim_end, float inv_peak) {
    int32_t idx = (int32_t)v - (int32_t)pad_left + (int32_t)trim_start;
    if (idx >= (int32_t)trim_start && idx <= (int32_t)trim_end)
        return ((float)((int16_t)SRAM_read_byte((uint16_t)idx) - 128)) * inv_peak;
    return 0.0f;
}

static void extract_mfcc(void) {
    uint16_t i;

    uint8_t peak_abs = 0;
    for (i = 0; i < TOTAL_SAMPLES; i++) {
        int16_t s = (int16_t)SRAM_read_byte(i) - 128;
        uint8_t a = (s >= 0) ? (uint8_t)s : (uint8_t)(-s);
        if (a > peak_abs) peak_abs = a;
    }
    if (peak_abs == 0) peak_abs = 1;
    float inv_peak = 1.0f / (float)peak_abs;

    uint8_t thresh = (uint8_t)((uint16_t)peak_abs * 15U / 1000U);
    if (thresh == 0) thresh = 1;

    uint16_t first_active = 0, last_active = TOTAL_SAMPLES - 1U;
    uint8_t found = 0;
    for (i = 0; i < TOTAL_SAMPLES; i++) {
        int16_t s = (int16_t)SRAM_read_byte(i) - 128;
        uint8_t a = (s >= 0) ? (uint8_t)s : (uint8_t)(-s);
        if (a > thresh) {
            if (!found) {
                first_active = i;
                found = 1;
            }
            last_active = i;
        }
    }

    uint16_t ts, te, tl;
    if (found) {
        ts = (first_active >= TRIM_MARGIN) ? (uint16_t)(first_active - TRIM_MARGIN) : 0U;
        te = (last_active + TRIM_MARGIN < TOTAL_SAMPLES) ? (uint16_t)(last_active + TRIM_MARGIN) : (TOTAL_SAMPLES - 1U);
    } else {
        ts = 0;
        te = TOTAL_SAMPLES - 1U;
    }
    tl = (uint16_t)(te - ts + 1U);
    uint16_t pad_left = (tl < TOTAL_SAMPLES) ? (uint16_t)((TOTAL_SAMPLES - tl) / 2U) : 0U;

    for (uint8_t fr = 0; fr < NUM_FRAMES; fr++) {
        uint16_t frame_start = (uint16_t)fr * (uint16_t)HOP_SIZE_SAMP;

        float s1[NUM_MEL_BINS];
        float s2[NUM_MEL_BINS];
        float coeff[NUM_MEL_BINS];
        for (uint8_t m = 0; m < NUM_MEL_BINS; m++) {
            coeff[m] = pgm_read_float(&goertzel_coeffs[m]);
            s1[m] = 0.0f;
            s2[m] = 0.0f;
        }

        for (uint16_t n = 0; n < FRAME_SIZE_SAMP; n++) {
            float x = read_virtual((uint16_t)(frame_start + n), pad_left, ts, te, inv_peak);
            for (uint8_t m = 0; m < NUM_MEL_BINS; m++) {
                float s0 = x + coeff[m] * s1[m] - s2[m];
                s2[m] = s1[m];
                s1[m] = s0;
            }
        }

        float log_mel[NUM_MEL_BINS];
        for (uint8_t m = 0; m < NUM_MEL_BINS; m++) {
            float power = s1[m] * s1[m] + s2[m] * s2[m] - coeff[m] * s1[m] * s2[m];
            if (power < 1e-10f) power = 1e-10f;
            log_mel[m] = logf(power);
        }

        uint16_t feat_idx = (uint16_t)fr * (uint16_t)NUM_MFCC;
        for (uint8_t c = 0; c < NUM_MFCC; c++) {
            float sum = 0.0f;
            for (uint8_t m = 0; m < NUM_MEL_BINS; m++)
                sum += log_mel[m] * pgm_read_float(&dct_matrix[c][m]);

            float mean = pgm_read_float(&norm_mean[c]);
            float stdv = pgm_read_float(&norm_std[c]);
            test_feat[feat_idx + c] = (sum - mean) / stdv;
        }
    }
}

/* ---------------- Dynamic Time Warping ---------------- */
static float template_z(uint8_t tidx, uint16_t coeff_idx) {
    int8_t q = (int8_t)pgm_read_byte(&templates[tidx][coeff_idx]);
    return (float)q * TEMPLATE_Z_SCALE;
}

static float dtw_distance(uint8_t tidx) {
    float prev[NUM_FRAMES];
    float curr[NUM_FRAMES];

    {
        float cost = 0.0f;
        for (uint8_t c = 0; c < NUM_MFCC; c++) {
            float d = test_feat[c] - template_z(tidx, c);
            cost += d * d;
        }
        prev[0] = cost;
    }
    for (uint8_t j = 1; j < NUM_FRAMES; j++) {
        uint16_t fj = (uint16_t)j * (uint16_t)NUM_MFCC;
        float cost = 0.0f;
        for (uint8_t c = 0; c < NUM_MFCC; c++) {
            float d = test_feat[fj + c] - template_z(tidx, (uint16_t)(fj + c));
            cost += d * d;
        }
        prev[j] = prev[j - 1U] + cost;
    }

    for (uint8_t i = 1; i < NUM_FRAMES; i++) {
        uint16_t fi = (uint16_t)i * (uint16_t)NUM_MFCC;

        for (uint8_t j = 0; j < NUM_FRAMES; j++) {
            uint16_t fj = (uint16_t)j * (uint16_t)NUM_MFCC;
            float cost = 0.0f;
            for (uint8_t c = 0; c < NUM_MFCC; c++) {
                float d = test_feat[fi + c] - template_z(tidx, (uint16_t)(fj + c));
                cost += d * d;
            }

            float best;
            if (j == 0) {
                best = prev[0];
            } else {
                best = prev[j];
                if (prev[j - 1U] < best) best = prev[j - 1U];
                if (curr[j - 1U] < best) best = curr[j - 1U];
            }
            curr[j] = cost + best;
        }
        memcpy(prev, curr, sizeof(prev));
    }
    return prev[NUM_FRAMES - 1U];
}

typedef struct {
    uint8_t word;
    uint8_t speaker;
} classify_result_t;

static classify_result_t classify_dtw_uart(void) {
    float min_dist = 1e30f;
    uint8_t best_t = 0;
    char nb[WORD_NAME_LEN];
    char sb[SPEAKER_NAME_LEN];
    classify_result_t out = {0, 0};

    for (uint8_t t = 0; t < NUM_TEMPLATES; t++) {
        uint8_t sp = (uint8_t)(t / NUM_WORDS);
        uint8_t wd = (uint8_t)(t % NUM_WORDS);
        float d = dtw_distance(t);

        strcpy_P(sb, (PGM_P)speaker_names[sp]);
        uart_puts(sb);
        uart_puts("/");
        strcpy_P(nb, (PGM_P)word_names[wd]);
        uart_puts(nb);
        uart_puts(": ");
        uart_print_cost(d);
        if (t + 1U < NUM_TEMPLATES) uart_puts(", ");

        if (d < min_dist) {
            min_dist = d;
            best_t = t;
        }
    }

    out.speaker = (uint8_t)(best_t / NUM_WORDS);
    out.word = (uint8_t)(best_t % NUM_WORDS);

    uart_puts("\nbest: ");
    strcpy_P(sb, (PGM_P)speaker_names[out.speaker]);
    uart_puts(sb);
    uart_puts("/");
    strcpy_P(nb, (PGM_P)word_names[out.word]);
    uart_puts(nb);
    uart_puts("\n");
    return out;
}

static void lcd_detected(uint8_t w, uint8_t sp) {
    char line1[17];
    char line2[17];
    char wnm[WORD_NAME_LEN];
    char snm[SPEAKER_NAME_LEN];

    strcpy_P(wnm, (PGM_P)word_names[w]);
    strcpy_P(snm, (PGM_P)speaker_names[sp]);
    strcpy(line1, "Word: ");
    strcat(line1, wnm);
    strcpy(line2, "Speaker: ");
    strcat(line2, snm);
    LCD_Clear();
    LCD_String_xy(0, 0, line1);
    LCD_String_xy(1, 0, line2);
}

static uint8_t adc_read_u8(void) {
    ADCSRA |= (1U << ADSC);
    while (ADCSRA & (1U << ADSC)) {
    }
    return ADCH;
}

static void show_home_lcd(void) {
    LCD_Clear();
    LCD_String_xy(0, 0, "Speech Recog.");
    LCD_String_xy(1, 0, "Ready...");
}

static void start_recording_sequence(void) {
    g_abort_capture = 0;
    g_trig_record = 0;
    g_recording_done = 0;
    g_sample_count = 0;
    g_capture_busy = 1;

    LCD_Clear();
    LCD_String_xy(0, 0, "Recording");
    uart_puts("Recording...\n");

    ADCSRA |= (1U << ADSC);
    while (ADCSRA & (1U << ADSC)) {
    }
    Timer1_start();
    while (!g_recording_done && !g_abort_capture) {
        if (uart_rx_ready()) {
            uint8_t c = uart_rx_byte();
            if (c == 's' || c == 'S') g_abort_capture = 1;
        }
    }
    Timer1_stop();

    if (g_abort_capture) {
        g_abort_capture = 0;
        g_capture_busy = 0;
        uart_puts("Stopped.\n");
        show_home_lcd();
        return;
    }

    LCD_String_xy(0, 0, "Processing");
    uart_puts("Processing...\n");
    uart_puts("===================================================\n");
    extract_mfcc();

    classify_result_t result = classify_dtw_uart();

    char nameb[WORD_NAME_LEN];
    char spkb[SPEAKER_NAME_LEN];
    strcpy_P(nameb, (PGM_P)word_names[result.word]);
    strcpy_P(spkb, (PGM_P)speaker_names[result.speaker]);
    lcd_detected(result.word, result.speaker);
    uart_puts("Detected: ");
    uart_puts(nameb);
    uart_puts(" (");
    uart_puts(spkb);
    uart_puts(")\n");
    led_show_word(result.word);

    g_recording_done = 0;
    g_capture_busy = 0;
}

int main(void) {
    DDRB |= (1U << PB0) | (1U << PB1) | (1U << SRAM_CS_BIT) | (1U << SPI_MOSI) | (1U << SPI_SCK);
    DDRB &= (uint8_t) ~(1U << SPI_MISO);
    DDRA |= (1U << PA1) | (1U << PA2) | (1U << PA3) | (1U << PA4) | (1U << PA5) | (1U << PA6);
    DDRA &= (uint8_t) ~(1U << PA0);
    PORTB |= (1U << PB0) | (1U << PB1) | (1U << SRAM_CS_BIT);

    leds_all_off();
    SPI_init();
    SRAM_init();
    ADC_init();
    Timer1_init();
    INT0_init();
    uart_init();
    LCD_Init();
    Timer1_stop();

    sei();

    if (!SRAM_selftest()) {
        LCD_Clear();
        LCD_String_xy(0, 0, "SRAM FAIL!");
        uart_puts("SRAM FAIL!\n");
        while (1) {
        }
    }

    uart_puts("===================================================\n"
            "Welcome To Speech Recognition System AVR ATmega32A\n"
              "press r/R to record, d/D to debug, s/S to stop.\n"
              "===================================================\n\n");

    show_home_lcd();

    uint8_t debug_mode = 0;

    for (;;) {
        if (uart_rx_ready()) {
            uint8_t ch = uart_rx_byte();
            if (ch == 's' || ch == 'S') {
                g_abort_capture = 1;
                debug_mode = 0;
                Timer1_stop();
                g_recording_done = 1;
                show_home_lcd();
                uart_puts("Stopped.\n");
                g_abort_capture = 0;
            } else if (ch == 'd' || ch == 'D') {
                g_abort_capture = 0;
                debug_mode = 1;
                uart_puts("Debug ADC (LCD). Press s/S to stop.\n");
            } else if (ch == 'r' || ch == 'R') {
                debug_mode = 0;
                start_recording_sequence();
            }
        }

        if (debug_mode) {
            if (uart_rx_ready()) {
                uint8_t c = uart_rx_byte();
                if (c == 's' || c == 'S') {
                    g_abort_capture = 0;
                    debug_mode = 0;
                    show_home_lcd();
                    uart_puts("Stopped.\n");
                }
            }
            uint16_t v = (uint16_t)((uint16_t)adc_read_u8() << 2);
            LCD_Clear();
            LCD_String_xy(0, 0, "ADC:");
            {
                char digits[6];
                uint8_t p = 0;
                uint16_t t = v;
                if (t == 0U)
                    digits[p++] = '0';
                else
                    while (t > 0U && p < sizeof(digits)) {
                        digits[p++] = (char)('0' + (t % 10U));
                        t /= 10U;
                    }
                LCD_Gotoxy(0, 4);
                while (p > 0U) LCD_Char((unsigned char)digits[--p]);
                LCD_String("    ");
            }
            _delay_ms(120);
            continue;
        }

        if (g_trig_record && !debug_mode) {
            g_trig_record = 0;
            start_recording_sequence();
        }
    }
}
