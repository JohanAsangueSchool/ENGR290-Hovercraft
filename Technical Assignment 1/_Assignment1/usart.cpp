/*
 * Assignment1
 * usart.cpp
 *
 * Author : Team 11
 */

#include "usart.h"
#include "config.h"

void USART_Init() {
	uint16_t ubrr = (F_CPU / (USART_BAUD_RATE * 16UL)) - 1;
	
	UBRR0 = ubrr;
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