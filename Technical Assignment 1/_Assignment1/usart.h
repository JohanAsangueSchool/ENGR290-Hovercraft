/*
 * Assignment1
 * usart.h
 *
 * Author : Team 11
 */ 

#ifndef UART_H_
#define UART_H_

/*
* Initialize the USART channel.
*/
void USART_Init();

/*
* Send a character via USART.
*/
void USART_Send(char data);

/*
* Send a character string via USART.
*/
void USART_Send(const char* message);

#endif /* UART_H_ */