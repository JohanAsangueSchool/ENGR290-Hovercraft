/*
 * Assignment1
 * ir.cpp
 *
 * Author : Team 11
 */

#include "ir.h"
#include "config.h"

void IR_Init() {
	IR_PIN_DDR &= ~(1 << IR_PIN);
	
	ADMUX = (1 << REFS0) | (1 << ADLAR);
	ADMUX |= (IR_ADC_MUX << MUX0);
	
	ADCSRA |= (1 << ADEN) | (1 << ADIE) | (7 << ADPS0);
}

void IR_ADC_Trigger() {
	ADCSRA |= (1 << ADSC);
}

float IR_ADC_Voltage_Conversion(unsigned int value) {
	return (value * 5.0f) / 256.0f;
}

float IR_Voltage_Length_Conversion(float value) {
	return 21.71f / (value - 0.13f);
}