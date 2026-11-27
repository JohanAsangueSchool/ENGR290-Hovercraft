/*
 * Assignment1
 * uss.cpp
 *
 * Author : Team 11
 */

#include "uss.h"
#include "config.h"

void USS_Init() {
	USS_PIN_READ_DDR &= ~(1 << USS_PIN_READ);
	USS_PIN_TRIGGER_DDR |= (1 << USS_PIN_TRIGGER);
	
	EIMSK |= (1 << USS_EXT_INT);
	EICRA |= (1 << USS_EXT_INT_ISC0);
	EICRA &= ~(1 << USS_EXT_INT_ISC1);
}

void USS_Trigger() {
	USS_PIN_TRIGGER_PORT |= (1 << USS_PIN_TRIGGER);
	_delay_us(10);
	USS_PIN_TRIGGER_PORT &= ~(1 << USS_PIN_TRIGGER);
}

float USS_Count_Time_Conversion(unsigned long value) {
	return value * 64000.0f / F_CPU;
}

float USS_Time_Length_Conversion(float value) {
	return value * 17.15f;
}