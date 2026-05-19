#define F_CPU 11059200UL

#include <avr/io.h>
#include <util/delay.h>

#define SRAM_CS PB4

//--------------------------------
// SPI INIT
//--------------------------------

void SPI_Init(void)
{
    // MOSI, SCK, CS OUTPUT
    DDRB |= (1<<PB5) | (1<<PB7) | (1<<SRAM_CS);

    // MISO INPUT
    DDRB &= ~(1<<PB6);

    // CS HIGH
    PORTB |= (1<<SRAM_CS);

    /*
        SPI Enable
        Master mode
        VERY SLOW CLOCK
        Fosc/128
    */
    SPCR =
        (1<<SPE)  |
        (1<<MSTR)|
        (1<<SPR1)|
        (1<<SPR0);

    SPSR = 0;
}

//--------------------------------
// SPI TRANSFER
//--------------------------------

uint8_t SPI_Transfer(uint8_t data)
{
    SPDR = data;

    while(!(SPSR & (1<<SPIF)));

    return SPDR;
}

//--------------------------------
// SRAM COMMANDS
//--------------------------------

#define SRAM_READ   0x03
#define SRAM_WRITE  0x02
#define SRAM_WRSR   0x01

void SRAM_Select(void)
{
    PORTB &= ~(1<<SRAM_CS);
}

void SRAM_Deselect(void)
{
    PORTB |= (1<<SRAM_CS);
}

void SRAM_Init(void)
{
    SRAM_Select();

    SPI_Transfer(SRAM_WRSR);

    // Sequential mode
    SPI_Transfer(0x40);

    SRAM_Deselect();
}

void SRAM_WriteByte(uint16_t addr, uint8_t data)
{
    SRAM_Select();

    SPI_Transfer(SRAM_WRITE);

    SPI_Transfer((addr >> 8) & 0xFF);
    SPI_Transfer(addr & 0xFF);

    SPI_Transfer(data);

    SRAM_Deselect();
}

uint8_t SRAM_ReadByte(uint16_t addr)
{
    uint8_t data;

    SRAM_Select();

    SPI_Transfer(SRAM_READ);

    SPI_Transfer((addr >> 8) & 0xFF);
    SPI_Transfer(addr & 0xFF);

    data = SPI_Transfer(0xFF);

    SRAM_Deselect();

    return data;
}

//--------------------------------
// MAIN TEST
//--------------------------------

int main(void)
{
    uint8_t value;

    // LEDs output for debug
    DDRA = 0xFF;

    SPI_Init();

    _delay_ms(100);

    SRAM_Init();

    // Write byte
    SRAM_WriteByte(0x1234, 0x5A);

    _delay_ms(10);

    // Read byte
    value = SRAM_ReadByte(0x1234);

while(1)
{
    if(value == 0x5A)
    {
        // SUCCESS
        PORTA = 0xFF;
        _delay_ms(200);

        PORTA = 0x00;
        _delay_ms(200);
    }
    else
    {
        // FAIL
        PORTA = 0x00;
    }
}
}
