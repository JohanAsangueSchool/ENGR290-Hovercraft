
#define F_CPU 16000000UL
#define OVERFLOW_TOP 2500
#define USS_READING_PIN PD3
#define USS_TRIGGER_PIN PB5

#include <stdio.h>

#include <avr/interrupt.h>
#include <avr/io.h>
#include <util/atomic.h>
#include <util/delay.h>

volatile uint32_t overflow_count = 0;
volatile uint32_t uss_reading_tcnt1 = 0;
volatile bool uss_reading_started = false;
volatile bool uss_measurement_ready = false;
volatile uint32_t uss_measurement = 0;

ISR(TIMER1_OVF_vect) {
	overflow_count++;
}

// 2. Remove useless ATOMIC_BLOCK inside ISR and handle pending overflow flag (TOV1)
ISR(INT1_vect) {
	uint16_t tcnt = TCNT1;
	uint32_t ovf = overflow_count;

	// If Timer1 overflowed just before this ISR ran, TOV1 is set but OVF ISR hasn't run yet
	if ((TIFR1 & (1 << TOV1)) && (tcnt < (OVERFLOW_TOP / 2))) {
		ovf++;
	}

	uint32_t current_ticks = tcnt + (ovf * (uint32_t)OVERFLOW_TOP);

	if (PIND & (1 << USS_READING_PIN)) {
		uss_reading_tcnt1 = current_ticks;
		uss_reading_started = true;
	}
	else if (uss_reading_started) {
		uss_measurement = current_ticks - uss_reading_tcnt1;
		uss_reading_started = false;
		uss_measurement_ready = true;
	}
}


void USART_Init(unsigned int baud) {
	uint16_t ubrr = (F_CPU / (baud * 16UL)) - 1;
	
	UBRR0 = ubrr;
	UCSR0B |= (1 << TXEN0);
	UCSR0C |= (3 << UCSZ00);
}

void USART_SendChar(unsigned char data) {
	while (!(UCSR0A & (1<<UDRE0)));
	UDR0 = data;
}

void USART_SendMessage(const char* message) {
	while(*message) USART_SendChar(*(message++));	
}

void Timer_Init() {
	ICR1 = OVERFLOW_TOP;
	TCCR1A |= (1 << WGM11);
	TCCR1B |= (1 << WGM12) | (1 << WGM13) | (1 << CS10);

	TIMSK1 |= (1 << TOIE1);
}

void Interrupts_Init() {
	sei();
	
	EIMSK |= (1 << INT1);
	EICRA |= (1 << ISC10);
	EICRA &= ~(1 << ISC11);
}

void USS_Init() {
	DDRB |= (1 << USS_TRIGGER_PIN);
	DDRD &= ~(1 << USS_READING_PIN);
}

void USS_Trigger() {
	PORTB |= (1 << USS_TRIGGER_PIN);
	_delay_us(10);
	PORTB &= ~(1 << USS_TRIGGER_PIN);
}


void Servo_Init() {
	DDRB |= (1 << PB1);
	ICR1 = OVERFLOW_TOP;
	TCCR1A |= (1 << COM1A1) | (1 << WGM11);
	TCCR1B |= (1 << WGM13) | (1 << WGM12) | (1 << CS11) | (1 << CS10);
}

void Servo_SetAngle(uint8_t a) {
	if (a <= 180) {
		OCR1A = (a * 5 / 2) + 150;
	}
}


// 3. Use ATOMIC_BLOCK in main() and 64-bit unsigned math (170000ULL)
int main(void) {
	USART_Init(9600);
	Timer_Init();
	USS_Init();
	Interrupts_Init();
	
	USART_SendMessage("\r\nUSS measurement.\r\n");
	USS_Trigger();
	
	while (1) {
		if (uss_measurement_ready) {
			uint32_t ticks;
			ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
				ticks = uss_measurement;
				uss_measurement_ready = false;
			}

			char message[128];
			uint32_t mm = (170000ULL * ticks) / F_CPU;
			snprintf(message, sizeof(message), "Measurement ready: %lu.\r\n", mm);
			USART_SendMessage(message);

			_delay_ms(1000);
			USS_Trigger();
		}
	}
}
