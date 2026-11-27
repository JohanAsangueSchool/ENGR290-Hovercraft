/*
 * Assignment1
 * main.cpp
 *
 * Author : Team 11
 */

#include <stdio.h>

#include "config.h"
#include "ir.h"
#include "usart.h"
#include "uss.h"

volatile bool outside_range = false;
volatile unsigned int timer0_ms_count = 0;
volatile float last_distance = -1.0f;
volatile bool measurement_ready = false;
volatile unsigned int measurement_value = 0;

volatile bool uss_reading_started = false;
volatile unsigned long uss_tcnt1_start = 0;
volatile unsigned int timer1_overflow_count = 0;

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

ISR(USS_EXT_INT_OVF_VECT) {
	if(SENSOR_MODE) {
		if (!uss_reading_started && (USS_PIN_READ_PIN & (1 << USS_PIN_READ))) {
			timer1_overflow_count = 0;
			uss_tcnt1_start = TCNT1 + (timer1_overflow_count * (TIMER1_TOP + 1));
			uss_reading_started = true;
		}
		else {
			if(uss_reading_started) {
				measurement_value = (TCNT1 + (timer1_overflow_count * (TIMER1_TOP + 1))) - uss_tcnt1_start;
				timer1_overflow_count = 0;
				uss_reading_started = false;
				measurement_ready = true;
			}
		}
	}
}

void Timer0_Init() {
	OCR0A = 249; // 1 ms with 64 pre scaler
	TIMSK0 |= (1 << OCIE0A);
	TCCR0A |= (1 << WGM01);
	TCCR0B |= (1 << CS01) | (1 << CS00);
}

void Timer1_Init() {
	ICR1 = TIMER1_TOP;
	TIMSK1 |= (1 << TOIE1);
	TCCR1A |= (1 << WGM11);
	TCCR1B |= (1 << WGM13) | (1 << WGM12) | (1 << CS11) | (1 << CS10);
}

void Timer2_Init() {
	TCCR2A |= (1 << COM2A1) | (1 << COM2A0) | (1 << WGM21) | (1 << WGM20);
	TCCR2B |= (1 << CS20);
}

uint8_t OCR_From_Distance(float distance) {
	if(distance <= DISTANCE_MIN_CM || distance >= DISTANCE_MAX_CM) {
		if (!outside_range) {
			outside_range = true;
			timer0_ms_count = 0;
			LED_L_PIN_PORT |= (1 << LED_L_PIN);
		}
		
		return distance <= DISTANCE_MIN_CM ? 255 : 0;
	}
	
	if (outside_range) {
		outside_range = false;
		LED_L_PIN_PORT &= ~(1 << LED_L_PIN);
	}
	
	return (uint8_t)(255.0f * (DISTANCE_MAX_CM - distance)/(DISTANCE_MAX_CM - DISTANCE_MIN_CM));
}

int main(void) {
	sei();
	USART_Init();
	Timer0_Init();
	Timer1_Init();
	Timer2_Init();
	
	LED_PIN_DDR |= (1 << LED_PIN);
	LED_L_PIN_DDR |= (1 << LED_L_PIN);
	
	const char *label, *unit;
	
	if (SENSOR_MODE) {
		label = "USS";
		unit = "ms";
		
		USS_Init();
		USS_Trigger();
	}
	else {
		label = "IR";
		unit = "V";
		
		IR_Init();
		IR_ADC_Trigger();
	}
	
	char message[128];
	snprintf(
		message,
		sizeof(message),
		"\rStarting %s Sensor Test.\r\n",
		label
	);
	
	USART_Send(message);
	
    while (1) {
		if(measurement_ready) {
			float value, distance;

			if (SENSOR_MODE) {
				value = USS_Count_Time_Conversion(measurement_value);
				distance = USS_Time_Length_Conversion(value);
			} else {
				value = IR_ADC_Voltage_Conversion(measurement_value);
				distance = IR_Voltage_Length_Conversion(value);
			}
			
			if (last_distance == -1.0f || fabsf(distance - last_distance) >= 0.3f) {
				last_distance = distance;
				OCR2A = OCR_From_Distance(distance);
				unsigned int value_x1000 = value * 1000.0f;
				unsigned int distance_x10 = distance * 10.0f;

				snprintf(
					message,
					sizeof(message),
					"%s Measurement: %u; %u.%03u %s; %u.%u cm.\n\r",
					label,
					measurement_value,
					value_x1000 / 1000,
					value_x1000 % 1000,
					unit,
					distance_x10 / 10,
					distance_x10 % 10
				);
				USART_Send(message);
			}
			
			_delay_ms(50);
			measurement_ready = false;
			if (SENSOR_MODE) USS_Trigger();
			else IR_ADC_Trigger();
		}
		else if(outside_range && timer0_ms_count >= 750) {
			LED_L_PIN_PORT ^= (1 << LED_L_PIN);
			timer0_ms_count = 0;
		}
    }
}

