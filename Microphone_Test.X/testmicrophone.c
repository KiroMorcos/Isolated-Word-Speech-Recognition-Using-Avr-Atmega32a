#include <avr/io.h>
#include <avr/interrupt.h>

#define F_CPU 11059200UL
#define BAUD 115200
#define MYUBRR ((F_CPU / (16UL * BAUD)) - 1)

void UART_Init(unsigned int ubrr) {
    UBRRH = (unsigned char)(ubrr >> 8);
    UBRRL = (unsigned char)ubrr;
    UCSRB = (1 << TXEN);
    // 8-bit data, 1 stop bit
    UCSRC = (1 << URSEL) | (3 << UCSZ0);
}

void UART_Transmit(unsigned char data) {
    while (!(UCSRA & (1 << UDRE)));
    UDR = data;
}

void ADC_Init() {

    // AVCC reference
    // Left adjust result
    // ADC0 selected
    ADMUX =
        (1 << REFS0) |
        (1 << ADLAR);

    // Enable ADC
    // Enable ADC interrupt
    // Prescaler = 64
    ADCSRA =
        (1 << ADEN)  |
        (1 << ADIE)  |
        (1 << ADPS2) |
        (1 << ADPS1);
}

void Timer0_Init() {
    TCCR0 = (1<<WGM01) | (1<<CS01);
    OCR0 = 172;
    TIMSK |= (1 << OCIE0);
}

ISR(TIMER0_COMP_vect) {
    ADCSRA |= (1 << ADSC);
}

ISR(ADC_vect) {
    UART_Transmit(ADCH);
}

int main() {
    UART_Init(MYUBRR);
    ADC_Init();
    for(volatile long i=0; i<10000; i++);
    Timer0_Init();
    sei(); 
    while(1) {
    }
}