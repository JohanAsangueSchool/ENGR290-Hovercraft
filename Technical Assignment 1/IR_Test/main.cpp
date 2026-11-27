#define F_CPU 16000000UL
#include <avr/io.h>
#include <util/delay.h>
#include <stdio.h>
#include <math.h>

#define BAUD 9600
#define UBRR_VAL ((F_CPU / (16UL * BAUD)) - 1)

// Tune these two values to match your hardware and target surface:
// VREF_MV: actual 5V rail in millivolts (often ~4600-5000 mV on USB-powered Nano)
// SCALE_A: curve multiplier (start at 21.5f; adjust via SCALE_A * (actual_cm / measured_cm))
#define VREF_MV 5000U
#define SCALE_A  7.1f
#define EXP_B    (-1.173f)

static void uart_init(void) {
	UBRR0H = (uint8_t)(UBRR_VAL >> 8);
	UBRR0L = (uint8_t)(UBRR_VAL & 0xFF);
	UCSR0B = (1 << TXEN0);                  // Enable UART transmitter (TXD / PD1)
	UCSR0C = (1 << UCSZ01) | (1 << UCSZ00); // 8N1
}

static void uart_putchar(char c) {
	if (c == '\n') {
		while (!(UCSR0A & (1 << UDRE0))) {}
		UDR0 = '\r';
	}
	while (!(UCSR0A & (1 << UDRE0))) {}
	UDR0 = (uint8_t)c;
}

static void adc_init(void) {
	ADMUX = (1 << REFS0); // AVcc reference, ADC0 initially selected
	ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0); // Prescaler 128
	DIDR0 = (1 << ADC0D); // Disable digital input buffer on PC0 (A0)
}

static uint16_t adc_read_channel0(void) {
	ADMUX = (ADMUX & 0xF0) | 0x00; // Select ADC0 (A0)
	ADCSRA |= (1 << ADSC);          // Start conversion
	while (ADCSRA & (1 << ADSC)) {} // Wait for completion
	return ADC;                     // 10-bit result (0..1023)
}

static uint16_t adc_read_averaged(uint8_t samples) {
	uint32_t sum = 0;
	for (uint8_t i = 0; i < samples; i++) {
		sum += adc_read_channel0();
		_delay_ms(2);
	}
	return (uint16_t)(sum / samples);
}

int main(void) {
	char buf[72];
	uart_init();
	adc_init();
	_delay_ms(200);

	while (1) {
		uint16_t raw = adc_read_averaged(16);
		uint16_t mv = (uint16_t)(((uint32_t)raw * (uint32_t)VREF_MV) / 1023UL);

		if (mv < 50U) {
			snprintf(buf, sizeof(buf), "ADC: %u | V: %u.%02u V | Out of range / too far\n",
			raw, mv / 1000U, (mv % 1000U) / 10U);
			} else {
			float v = (float)mv / 1000.0f;
			float dist_cm = SCALE_A * powf(v, EXP_B);

			if (dist_cm < 0.0f) {
				dist_cm = 0.0f;
			}
			if (dist_cm > 250.0f) {
				dist_cm = 250.0f;
			}

			uint16_t dist_tenths = (uint16_t)(dist_cm * 10.0f + 0.5f);

			snprintf(buf, sizeof(buf), "ADC: %u | V: %u.%02u V | Dist: %u.%u cm\n",
			raw, mv / 1000U, (mv % 1000U) / 10U,
			dist_tenths / 10U, dist_tenths % 10U);
		}

		for (char *p = buf; *p; p++) {
			uart_putchar(*p);
		}

		_delay_ms(250);
	}
}