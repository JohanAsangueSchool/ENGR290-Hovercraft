/*
 * Assignment1
 * config.h
 *
 * Author : Team 11
 */


#ifndef CONFIG_H_
#define CONFIG_H_

#define F_CPU 16000000UL
#define TIMER1_TOP 2500
#define USART_BAUD_RATE 9600
#define SENSOR_MODE 1 // 0 for IR, 1 for USS

#define DISTANCE_MIN_CM 16.0f
#define DISTANCE_MAX_CM 49.0f

#define LED_PIN PB3
#define LED_PIN_DDR DDRB
#define LED_L_PIN PB5
#define LED_L_PIN_DDR DDRB
#define LED_L_PIN_PORT PORTB

#define IR_PIN PC1
#define IR_PIN_DDR DDRC
#define IR_ADC_MUX 1

#define USS_PIN_READ PD3
#define USS_PIN_TRIGGER PB5
#define USS_PIN_READ_DDR DDRD
#define USS_PIN_TRIGGER_DDR DDRB
#define USS_PIN_READ_PIN PIND
#define USS_PIN_TRIGGER_PORT PORTB
#define USS_EXT_INT INT1
#define USS_EXT_INT_ISC0 ISC10
#define USS_EXT_INT_ISC1 ISC11
#define USS_EXT_INT_OVF_VECT INT1_vect

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <math.h>

#endif /* CONFIG_H_ */