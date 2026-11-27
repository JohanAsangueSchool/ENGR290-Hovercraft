/*
 * Assignment1
 * main.cpp
 *
 * Author : Team 11
 */

/*
IR: P8, PC1 (ADC1)
US: P13, PD3 Echo (INT1), PB5 Trigger
*/

// 0 for IR, 1 for US
#define SENSOR_MODE 0

#if SENSOR_MODE
	#define MIN_VALUE 14912U // 0.932 ms at 16 MHz
	#define MAX_VALUE 45712U // 2.857 ms at 16 MHz
#else
	#define MIN_VALUE 42U
	#define MAX_VALUE 109U
#endif

#define F_CPU 16000000UL
#define TIMER1_TOP 2500U
#define USART_BAUD_RATE 9600U

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>

#include <stdio.h>

const uint8_t IR_THRESOLDS[] = {45, 48, 53, 58, 65, 75, 88};

volatile bool us_reading_started = false;
volatile unsigned long us_tcnt1_start = 0;
volatile unsigned int timer1_overflow_count = 0;

volatile bool outside_range = false;
volatile bool measurement_ready = false;
volatile unsigned int timer0_ms_count = 0;
volatile unsigned int measurement_value = 0;

// Used for L blinking.
void Timer0_Init() {
	OCR0A = 249; // 1 ms with 64 pre scaler
	TIMSK0 |= (1 << OCIE0A);
	TCCR0A |= (1 << WGM01);
	TCCR0B |= (1 << CS01) | (1 << CS00);
}

// Used for US measurement.
void Timer1_Init() {
	ICR1 = TIMER1_TOP - 1;
	TIMSK1 |= (1 << TOIE1);
	TCCR1A |= (1 << WGM11);
	TCCR1B |= (1 << WGM13) | (1 << WGM12) | (1 << CS10);
}

// Used for D3 PWM.
void Timer2_Init() {
	TCCR2A |= (1 << COM2A1) | (1 << COM2A0) | (1 << WGM21) | (1 << WGM20);
	TCCR2B |= (1 << CS20);
}

void USART_Init() {
	UBRR0 = (uint16_t)((F_CPU / (USART_BAUD_RATE * 16UL)) - 1);
	UCSR0B |= (1 << TXEN0);
	UCSR0C |= (3 << UCSZ00);
}

void USART_Send(char data) {
	while (!(UCSR0A & (1<<UDRE0)));
	UDR0 = data;
}

void USART_Send(const char* message) {
	while(*message) USART_Send(*(message++));
}

void Leds_Init() {
	DDRB |= (1 << PB3);
	DDRB |= (1 << PB5);
}

uint8_t OCR_Value(unsigned int value) {
	if (value <= MIN_VALUE || value >= MAX_VALUE) {
		if (!outside_range) {
			outside_range = true;
			timer0_ms_count = 0;
		}
		
		return value <= MIN_VALUE ? (SENSOR_MODE ? 255U : 0) : (SENSOR_MODE ? 0 : 255U);
	} else {
		if(outside_range) outside_range = false;
		
		if(SENSOR_MODE) {
			return ((MAX_VALUE - value) * 255UL / (MAX_VALUE - MIN_VALUE)); // 255UL to avoid overflow.
		}
		else {
			for (uint8_t i = 0; i < 7; i++)
			{
				if (value < IR_THRESOLDS[i]) return i * 32U; // 32 because of 256 / 8
			}
			
			return 224U;
		}
	}
}

void IR_Init() {
	DDRC &= ~(1 << PC1);
	ADMUX |= (1 << ADLAR) | (1 << MUX0);
	ADCSRA |= (1 << ADEN) | (1 << ADIE) | (7 << ADPS0);
}

void IR_Trigger() {
	ADCSRA |= (1 << ADSC);
}

void US_Init() {
	DDRD &= ~(1 << PD3);
	EIMSK |= (1 << INT1);
	EICRA |= (1 << ISC10);
	EICRA &= ~(1 << ISC11);
}

void US_Trigger() {
	PORTB |= (1 << PB5);
	_delay_us(10);
	PORTB &= ~(1 << PB5);
}

ISR(TIMER0_COMPA_vect) {
	timer0_ms_count++;
}

ISR(TIMER1_OVF_vect) {
	timer1_overflow_count++;
}

ISR(ADC_vect) {
	if(!SENSOR_MODE) {
		measurement_value = ADCH;
		measurement_ready = true;
	}
}

ISR(INT1_vect) {
	if(SENSOR_MODE) {
		TIMSK1 &= ~(1 << TOIE1);
		unsigned int tcnt1_value = TCNT1;
		TIMSK1 |= (1 << TOIE1);
		
		if (!us_reading_started && (PIND & (1 << PD3))) {
			timer1_overflow_count = 0;
			us_tcnt1_start = tcnt1_value;
			us_reading_started = true;
		}
		else if(us_reading_started) {
				measurement_value = (tcnt1_value + (timer1_overflow_count * TIMER1_TOP)) - us_tcnt1_start;
				timer1_overflow_count = 0;
				us_reading_started = false;
				measurement_ready = true;
		}
	}
}

int main(void)
{
	sei();
	
	Leds_Init();
	USART_Init();
	Timer0_Init();
	Timer1_Init();
	Timer2_Init();
	
	char message[32];
	USART_Send("Starting Experiment.\n\r");
	
	if(SENSOR_MODE) {
		US_Init();
		US_Trigger();
	}
	else {
		IR_Init();
		IR_Trigger();
	}
	
	
    while (1) 
    {
		if(measurement_ready) {
			OCR2A = OCR_Value(measurement_value);
			
			snprintf(
				message,
				sizeof(message),
				"Measurement: %u\n\r",
				measurement_value
			);
			USART_Send(message);
			
			_delay_ms(50);
			measurement_ready = false;
			if (SENSOR_MODE) US_Trigger();
			else IR_Trigger();
		}
		else if(outside_range && timer0_ms_count >= 750) {
			PORTB ^= (1 << PB5);
			timer0_ms_count = 0;
		}
    }
}

