/*
 * ENGR290 - Team 11 - TEST ROTATE (US reading at a fixed servo angle)
 *
 * Holds the servo at SERVO_DEG and prints the US distance every PRINT_MS.
 * US reading: same as Test_Manual (Timer2 ping every 60 ms, INT1 echo
 * timed with Timer1, median of the last 3 echoes, 999 = out of range).
 *
 * Wiring: servo PB1 (OC1A), HC-SR04 TRIG PB5 / ECHO PD3 (INT1)
 */

#define F_CPU 16000000UL

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <util/atomic.h>

/* ---------------- SETTINGS ---------------- */
#define SERVO_DEG           -90       // fixed servo angle, -90 .. +90
#define PRINT_MS            200U    // print period

#define US_PERIOD_MS        60U     // one ping every 60 ms
#define US_ECHO_TIMEOUT_US  30000U  // longer echo = no echo
#define US_MISS_MAX         4       // misses in a row before 999
#define US_NONE             0xFFFFU

/* ---------------- UART (9600 baud) ---------------- */
static void UART_Init(void)
{
	UBRR0 = 207;                                // 9600 baud with U2X
	UCSR0A = (1 << U2X0);
	UCSR0B = (1 << TXEN0);
	UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

static void UART_Puts(const char *s)
{
	while (*s) {
		while (!(UCSR0A & (1 << UDRE0))) {}
		UDR0 = *s++;
	}
}

/* ---------------- SERVO (Timer1, 50 Hz, 0.5 us ticks) ---------------- */
static volatile uint32_t t1_ovf = 0;            // Timer1 overflows (every 20 ms)

ISR(TIMER1_OVF_vect) { t1_ovf++; }

static void Servo_Init(int deg)
{
	DDRB |= (1 << PB1);
	ICR1 = 39999;                                           // 20 ms
	TCCR1A = (1 << COM1A1) | (1 << WGM11);                  // fast PWM, TOP = ICR1
	TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);     // /8 -> 0.5 us
	OCR1A = (uint16_t)((1500 + deg * 10) * 2);              // 10 us per deg
	TIMSK1 |= (1 << TOIE1);
}

/* ---------------- HC-SR04 ---------------- */
static volatile uint16_t us_echo[3] = { US_NONE, US_NONE, US_NONE };  // echo width, us
static volatile uint8_t us_idx = 0;
static volatile uint32_t echo_rise = 0;
static volatile bool echo_rise_seen = false;
static volatile bool echo_got = false;
static volatile uint8_t us_misses = 0;

// Timer1 time in 0.5 us ticks (call with interrupts off).
static uint32_t T1_Ticks(void)
{
	uint16_t tcnt = TCNT1;
	uint32_t ovf = t1_ovf;
	if ((TIFR1 & (1 << TOV1)) && tcnt < 20000U) ovf++;     // overflow not yet counted
	return ovf * 40000UL + tcnt;
}

static void US_Store(uint16_t w)
{
	us_echo[us_idx] = w;
	us_idx = (uint8_t)((us_idx + 1U) % 3U);
}

// Both ECHO edges.
ISR(INT1_vect)
{
	uint32_t t = T1_Ticks();
	if (PIND & (1 << PD3)) {
		echo_rise = t;
		echo_rise_seen = true;
	} else if (echo_rise_seen) {
		echo_rise_seen = false;
		uint32_t w_us = (t - echo_rise) / 2UL;
		if (w_us < US_ECHO_TIMEOUT_US) {
			US_Store((uint16_t)w_us);
			echo_got = true;
			us_misses = 0;
		}
	}
}

// Timer2, every 1 ms: ping every US_PERIOD_MS.
static volatile uint32_t ms_ticks = 0;

ISR(TIMER2_COMPA_vect)
{
	static uint8_t ms = 0, busy = 0;
	ms_ticks++;
	if (++ms < US_PERIOD_MS) return;
	// ECHO still high: wait (max 250 ms), else the module ignores the ping.
	if ((PIND & (1 << PD3)) && busy < 250U) { busy++; ms = US_PERIOD_MS; return; }
	busy = 0;
	ms = 0;

	if (!echo_got && ++us_misses >= US_MISS_MAX) {
		us_misses = US_MISS_MAX;
		US_Store(US_NONE);
	}
	echo_got = false;
	echo_rise_seen = false;
	PORTB |= (1 << PB5);
	_delay_us(12);
	PORTB &= ~(1 << PB5);
}

static void US_Init(void)
{
	DDRB |= (1 << PB5);                     // TRIG out
	DDRD &= ~(1 << PD3);                    // ECHO in
	EICRA |= (1 << ISC10);                  // INT1 on any edge
	EIMSK |= (1 << INT1);

	TCCR2A = (1 << WGM21);                  // Timer2 CTC, 1 ms
	TCCR2B = (1 << CS22);                   // /64
	OCR2A = 249;
	TIMSK2 = (1 << OCIE2A);
}

// Distance in cm, median of the last 3 echoes. 999 = out of range.
static int US_ReadCm(void)
{
	uint16_t a, b, c;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { a = us_echo[0]; b = us_echo[1]; c = us_echo[2]; }
	if (a > b) { uint16_t t = a; a = b; b = t; }
	if (b > c) b = c;
	uint16_t m = (a > b) ? a : b;
	if (m == US_NONE || m / 58U > 400U) return 999;
	return (int)(m / 58U);
}

static uint32_t millis(void)
{
	uint32_t m;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { m = ms_ticks; }
	return m;
}

/* ---------------- MAIN ---------------- */
int main(void)
{
	UART_Init();
	Servo_Init(SERVO_DEG);
	US_Init();
	sei();

	char buf[48];
	snprintf(buf, sizeof(buf), "\r\nTEST US, servo at %d deg\r\n", SERVO_DEG);
	UART_Puts(buf);

	uint32_t t_print = millis();
	while (1) {
		if ((uint32_t)(millis() - t_print) >= PRINT_MS) {
			t_print = millis();
			snprintf(buf, sizeof(buf), "us=%d cm\r\n", US_ReadCm());
			UART_Puts(buf);
		}
	}
}
