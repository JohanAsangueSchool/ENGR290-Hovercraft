/*
 * Test_Fans.cpp
 *
 * Created: 11/25/2026 10:17:55 AM
 * Author : johan
 */ 

#define F_CPU 16000000UL
#define TIMER1_TOP 2500U // 2500U

#include <avr/io.h>
#include <util/delay.h>

void Init_Fans() {
	// Lift Fan
	DDRD |= (1 << PD4);
	
	// Thrust Fan
	DDRD |= (1 << PD6);
	TCCR0A = (1 << COM2A1) | (1 << WGM00);
	TCCR0B = (1 << CS01);
}

void Servo_Init() {
	DDRB |= (1 << PB1);
	ICR1 = TIMER1_TOP;
	TCCR1A |= (1 << COM1A1) | (1 << WGM11);
	TCCR1B |= (1 << WGM13) | (1 << WGM12) | (1 << CS11) | (1 << CS10);
}

void Servo_SetAngle(uint8_t a) {
	if (a <= 180) {
		OCR1A = (a * 5 / 2) + 150;
	}
}

int main(void)
{
	Init_Fans();
	Servo_Init();
	
    PORTD |= (1 << PD4);
    Servo_SetAngle(90);
	OCR0A = 200;
	
    while (0)
    {
	    Servo_SetAngle(90);
	    OCR0A = 255;
		_delay_ms(2500);
		OCR0A = 0;
		_delay_ms(2500);
		Servo_SetAngle(180);
		_delay_ms(50);
		OCR0A = 255;
		_delay_ms(1500);
		OCR0A = 0;
		_delay_ms(1500);
    }
}

