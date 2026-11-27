/*
 * Test_ServoMotor.cpp
 *
 */ 

// Servo Motor port: P9, PB1 (OC1A)

#define F_CPU 16000000UL
#define TIMER1_TOP 2500U // 2500U

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>

#define F_CPU 16000000UL
#define TIMER1_TOP 2500U // 2500U

// Init Timer PWM
void Timer1_Init() {
	ICR1 = TIMER1_TOP;
	TCCR1A |= (1 << COM1A1) | (1 << WGM11);
	TCCR1B |= (1 << WGM13) | (1 << WGM12) | (1 << CS11) | (1 << CS10);
}

void Servo_Init() {
	DDRB |= (1 << PB1);
}

void Servo_SetAngle(uint8_t a) {
	if (a <= 180) {
		OCR1A = (a * 5 / 2) + 150;
	}
}

int main(void)
{
	Timer1_Init();
	Servo_Init();
	Servo_SetAngle(90);
	
    while (0) 
    {
		for(uint8_t i = 0; i < 3; i++)
		{
			Servo_SetAngle(i * 90);
			_delay_ms(1500);
		}
    }
}

