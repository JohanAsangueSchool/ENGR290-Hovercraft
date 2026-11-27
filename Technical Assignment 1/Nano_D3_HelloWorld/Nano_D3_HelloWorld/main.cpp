/*
 * Nano_D3_HelloWorld.cpp
 *
 * Created: 9/28/2026 9:01:55 PM
 * Author : Johan
 */ 

#define F_CPU 16000000UL

#include <avr/io.h>
#include <util/delay.h>


int main(void)
{
    DDRB |= (1 << PB3);
	TCCR2A = (1 << COM2A1) | (1 << WGM20);
	TCCR2B = (1 << CS21);
	
    while (1)
    {
	    OCR2A = 0;
	    _delay_ms(1000);
		OCR2A = 128;
		_delay_ms(1000);
		OCR2A = 255;
		_delay_ms(1000);
    }
}

