/*
 * ENGR290 - Team 11 - TEST MANUAL
 *
 * Hardware drivers only, no algorithm. Write your test in main().
 *
 *   US sensor     int     US_ReadCm(void)           distance in cm (median of 3, 999 = none)
 *                 int     US_ReadFreshCm(settle_ms) same, after a servo move (waits)
 *   IMU           bool    IMU_Read(imu_t *d)        accel m/s^2, gyro deg/s, temp C
 *                 bool    IMU_CalibrateGyro(void)   gyro bias (craft still)
 *   Servo         void    Servo_SetAngle(float deg) -90 .. +90, 0 = centre
 *   Thrust fan    void    Thrust_SetPWM(uint8_t p)  0 = off .. 255 = full
 *   Lift fan      void    Lift_Set(bool on)
 *   Time          uint32_t millis(void)             ms since boot
 *   Serial        void    UART_Puts(const char *s)  9600 baud, never cut
 *                 void    UART_Printf(fmt, ...)     printf style (no %f)
 *
 * Wiring (same as Full_Test)
 *   Lift fan   PD4 (on/off)          Thrust fan  PD6 / OC0A (PWM)
 *   Servo      PB1 / OC1A (P9)       HC-SR04     TRIG PB5, ECHO PD3 (INT1)
 *   MPU-6050   SDA PC4 / SCL PC5
 *
 * Timers
 *   Timer0  thrust PWM (~976 Hz)
 *   Timer1  servo 50 Hz (0.5 us ticks) + time stamps of the US echo
 *   Timer2  1 ms time base, also sends a US ping every US_PERIOD_MS
 *           (the US sensor runs by itself in the background)
 */

#define F_CPU 16000000UL

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdarg.h>
#include <math.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <util/atomic.h>

/* ============================================================
   SETTINGS
   ============================================================ */
// Pins
#define LIFT_FAN_PIN            PD4
#define THRUST_FAN_PIN          PD6     // OC0A
#define SERVO_PIN               PB1     // OC1A
#define US_TRIG_PIN             PB5
#define US_ECHO_PIN             PD3     // INT1
#define INVERT_LIFT_FAN         0       // 1 if LOW turns the lift fan on
#define FINISH_LED				PB3

// Servo (HS-311: 600..2400 us = 0..180 deg -> 10 us per deg)
#define SERVO_CENTER_US         1500
#define SERVO_US_PER_DEG        10
#define SERVO_TRIM_DEG          0.0f    // added to every angle (straight fan)
#define SERVO_MAX_DEG           90.0f   // angles are clamped to +-this

// HC-SR04
#define US_PERIOD_MS            60U     // one ping every 60 ms (datasheet minimum)
#define US_ECHO_TIMEOUT_US      30000U  // longer echo = module timeout = no echo
#define US_OUT_OF_RANGE         999.0f  // returned when nothing is in range

// MPU-6050
#define MPU_ADDR                0x68
#define ACC_LSB_PER_G           16384.0f    // +-2 g
#define GYRO_LSB_PER_DPS        65.5f       // +-500 deg/s
#define GRAVITY                 9.80665f
#define CAL_SAMPLES             300U
#define TWI_TIMEOUT             20000U

// UART
#define UART_BAUD               9600UL
#define UBRR_VALUE              (((F_CPU + 4UL * UART_BAUD) / (8UL * UART_BAUD)) - 1UL)
#define TX_BUF_SIZE             256U        // uint8_t indices wrap by themselves

#define STOP_CRUISE_CM 85.0f

/* ============================================================
   UART (interrupt driven: printing never blocks the loop)
   ============================================================ */
static volatile char tx_buf[TX_BUF_SIZE];
static volatile uint8_t tx_head = 0, tx_tail = 0;

static void UART_Init(void)
{
	UBRR0H = (uint8_t)(UBRR_VALUE >> 8);
	UBRR0L = (uint8_t)UBRR_VALUE;
	UCSR0A = (1 << U2X0);
	UCSR0B = (1 << TXEN0);
	UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

ISR(USART_UDRE_vect)
{
	if (tx_head == tx_tail) { UCSR0B &= ~(1 << UDRIE0); return; }
	UDR0 = tx_buf[tx_tail];
	tx_tail = (uint8_t)((tx_tail + 1U) & (TX_BUF_SIZE - 1U));
}

// Queue a string for sending. If the buffer is full the rest is dropped.
// Numbers: snprintf(buf, sizeof(buf), "%d", (int)x) -- avr printf has no %f.
void UART_Puts(const char *s)
{
	// Messages are never cut: when the buffer is full, wait for the ISR to
	// send some bytes. Sending at 9600 baud takes ~1 ms per character, so a
	// loop that prints faster than that will slow down to the serial speed:
	// print every 100-200 ms, not every loop.
	while (*s) {
		uint8_t next = (uint8_t)((tx_head + 1U) & (TX_BUF_SIZE - 1U));
		while (next == tx_tail) {
			if (!(SREG & (1 << SREG_I))) {
				// Interrupts off (e.g. inside an ATOMIC_BLOCK): the ISR cannot
				// run, send one byte by hand to make room.
				while (!(UCSR0A & (1 << UDRE0))) {}
				UDR0 = tx_buf[tx_tail];
				tx_tail = (uint8_t)((tx_tail + 1U) & (TX_BUF_SIZE - 1U));
			}
		}
		tx_buf[tx_head] = *s++;
		tx_head = next;
		UCSR0B |= (1 << UDRIE0);        // start sending right away
	}
}

// printf-style message, e.g. UART_Printf("d=%d yaw=%d\r\n", (int)d, (int)yaw);
// Integers only: avr printf has no %f (print x*100 as %d instead).
// At most 127 characters per call.
void UART_Printf(const char *fmt, ...)
{
	char b[128];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(b, sizeof(b), fmt, ap);
	va_end(ap);
	UART_Puts(b);
}

/* ============================================================
   LIFT FAN (on/off)
   ============================================================ */
void Lift_Set(bool on)
{
#if INVERT_LIFT_FAN
	on = !on;
#endif
	if (on) PORTD |=  (1 << LIFT_FAN_PIN);
	else    PORTD &= ~(1 << LIFT_FAN_PIN);
}

static void Lift_Init(void)
{
	DDRD |= (1 << LIFT_FAN_PIN);
	Lift_Set(false);
}

/* ============================================================
   THRUST FAN (Timer0 fast PWM on OC0A / PD6)
   ============================================================ */
static void Thrust_Init(void)
{
	DDRD |= (1 << THRUST_FAN_PIN);
	PORTD &= ~(1 << THRUST_FAN_PIN);
	TCCR0A = (1 << WGM01) | (1 << WGM00);   // fast PWM, output off for now
	TCCR0B = (1 << CS01) | (1 << CS00);     // /64 -> ~976 Hz
	OCR0A = 0;
}

// 0 = off, 255 = full.
void Thrust_SetPWM(uint8_t pwm)
{
	if (pwm == 0U) {
		// Fast PWM with OCR0A = 0 still gives a short pulse: disconnect.
		TCCR0A &= ~(1 << COM0A1);
		PORTD &= ~(1 << THRUST_FAN_PIN);
	} else {
		OCR0A = pwm;
		TCCR0A |= (1 << COM0A1);
	}
}

/* ============================================================
   SERVO (Timer1, 50 Hz, 0.5 us resolution, OC1A / PB1)
   Timer1 overflows every 20 ms: the overflow count is also used to time
   the US echo.
   ============================================================ */

static volatile uint32_t t1_ovf = 0;

ISR(TIMER1_OVF_vect) { t1_ovf++; }

static void Servo_Init(void)
{
	DDRB |= (1 << SERVO_PIN);
	ICR1 = 39999;                                           // 20 ms
	TCCR1A = (1 << COM1A1) | (1 << WGM11);                  // fast PWM, TOP = ICR1
	TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);     // /8 -> 0.5 us
	OCR1A = SERVO_CENTER_US * 2;
	TIMSK1 |= (1 << TOIE1);
}

// -90 .. +90 deg, 0 = centre. Which way is + depends on the servo mounting.
void Servo_SetAngle(float deg)
{
	deg += SERVO_TRIM_DEG;
	if (deg >  SERVO_MAX_DEG) deg =  SERVO_MAX_DEG;
	if (deg < -SERVO_MAX_DEG) deg = -SERVO_MAX_DEG;
	float us = (float)SERVO_CENTER_US + deg * (float)SERVO_US_PER_DEG;
	uint16_t ticks = (uint16_t)(us * 2.0f);
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { OCR1A = ticks; }    // 16-bit register
}

/* ============================================================
   HC-SR04 (same as Test_Rotate, runs in the background)
   Timer2 ISR (1 ms) sends a ping every US_PERIOD_MS (only when ECHO is
   low, else the module ignores it). INT1 time-stamps both ECHO edges with
   Timer1 + its overflow count. The last 3 echoes are kept.
   ============================================================ */
#define US_NONE             0xFFFFU

static volatile uint16_t us_echo[3] = { US_NONE, US_NONE, US_NONE };  // echo width, us
static volatile uint8_t us_idx = 0;
static volatile uint8_t us_count = 0;     // +1 per stored reading (one per ping)
static volatile uint32_t echo_rise = 0;
static volatile bool echo_rise_seen = false;
static volatile bool echo_got = false;

// Timer1 time in 0.5 us ticks (call with interrupts off).
static uint32_t T1_Ticks_ISR(void)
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
	us_count++;
}

// Both ECHO edges.
ISR(INT1_vect)
{
	uint32_t t = T1_Ticks_ISR();
	if (PIND & (1 << PD3)) {
		echo_rise = t;
		echo_rise_seen = true;
	} else if (echo_rise_seen) {
		echo_rise_seen = false;
		uint32_t w_us = (t - echo_rise) / 2UL;
		if (w_us < US_ECHO_TIMEOUT_US) {
			US_Store((uint16_t)w_us);
			echo_got = true;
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

	if (!echo_got) US_Store(US_NONE);          // previous ping got no echo: out of range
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

// Distance in cm from the last 3 readings (one per ping, 60 ms apart).
//   0 out of range -> median of the 3
//   1 out of range -> ignored, average of the other 2
//   2-3 out of range -> 999 (out of range)
int US_ReadCm(void)
{
	uint16_t e[3], v[3];
	uint8_t n = 0;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { e[0] = us_echo[0]; e[1] = us_echo[1]; e[2] = us_echo[2]; }

	for (uint8_t i = 0; i < 3; i++)                     // keep the valid ones
		if (e[i] != US_NONE && e[i] / 58U <= 400U) v[n++] = e[i];

	uint16_t m;
	if (n < 2) return 999;                              // more than 1 out of range
	if (n == 2) {
		m = (uint16_t)(((uint32_t)v[0] + v[1]) / 2U);   // single out of range ignored
	} else {                                            // median of 3
		uint16_t a = v[0], b = v[1], c = v[2];
		if (a > b) { uint16_t t = a; a = b; b = t; }
		if (b > c) b = c;
		m = (a > b) ? a : b;
	}
	return (int)(m / 58U);
}

// Milliseconds since boot.
uint32_t millis(void)
{
	uint32_t m;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { m = ms_ticks; }
	return m;
}

// Use after moving the servo: waits settle_ms for the servo to get there,
// then 4 new pings (~240 ms), so all 3 readings used by US_ReadCm() come
// from the new direction. Servo with the fan: ~350 ms per 90 deg.
static void Yaw_Keep(void);                 // in the IMU section

int US_ReadFreshCm(uint16_t settle_ms)
{
	uint32_t t0 = millis();
	while ((uint32_t)(millis() - t0) < settle_ms) Yaw_Keep();

	uint8_t c0, c;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { c0 = us_count; }
	do {
		Yaw_Keep();
		ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { c = us_count; }
	} while ((uint8_t)(c - c0) < 4U);
	return US_ReadCm();
}

/* ============================================================
   MPU-6050 (I2C, all waits have timeouts)
   ============================================================ */
typedef struct {
	float ax, ay, az;       // acceleration, m/s^2 (gravity included)
	float gx, gy, gz;       // angular rate, deg/s (bias removed after calibration)
	float temp_c;           // chip temperature, deg C
	float yaw_deg;          // heading, deg: integral of gz since the last
	                        // IMU_ResetYaw() (+ = same way as +gz), not wrapped
} imu_t;

static bool mpu_ok = false;
static float gyro_bias[3] = { 0.0f, 0.0f, 0.0f };   // raw LSB
static float yaw_deg = 0.0f;
static uint32_t yaw_t_last = 0;                     // Timer1 ticks (0.5 us)
static bool yaw_started = false;

// Timer1 time in 0.5 us ticks (for the yaw integration time step).
static uint32_t T1_Ticks(void)
{
	uint32_t t;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { t = T1_Ticks_ISR(); }
	return t;
}

// Yaw back to 0 (call when the craft points the way you call "0 deg").
void IMU_ResetYaw(void)
{
	yaw_deg = 0.0f;
	yaw_started = false;
}

static bool TWI_Wait(void)
{
	uint16_t g = TWI_TIMEOUT;
	while (!(TWCR & (1 << TWINT))) if (--g == 0) return false;
	return true;
}
static void TWI_Stop(void) { TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWSTO); }
static bool TWI_Start(uint8_t addr)
{
	TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
	if (!TWI_Wait()) return false;
	TWDR = addr;
	TWCR = (1 << TWINT) | (1 << TWEN);
	return TWI_Wait();
}
static bool TWI_Write(uint8_t d)
{
	TWDR = d;
	TWCR = (1 << TWINT) | (1 << TWEN);
	return TWI_Wait();
}
static bool TWI_Read(uint8_t *d, bool ack)
{
	TWCR = (1 << TWINT) | (1 << TWEN) | (ack ? (1 << TWEA) : 0);
	if (!TWI_Wait()) return false;
	*d = TWDR;
	return true;
}
static bool MPU_Write(uint8_t reg, uint8_t val)
{
	bool ok = TWI_Start(MPU_ADDR << 1) && TWI_Write(reg) && TWI_Write(val);
	TWI_Stop();
	_delay_ms(2);
	return ok;
}

// raw[0..6] = ax, ay, az, temp, gx, gy, gz
static bool MPU_ReadRaw(int16_t raw[7])
{
	uint8_t b[14];
	if (!TWI_Start(MPU_ADDR << 1) || !TWI_Write(0x3B) || !TWI_Start((MPU_ADDR << 1) | 1)) {
		TWI_Stop();
		return false;
	}
	for (uint8_t i = 0; i < 14; i++)
		if (!TWI_Read(&b[i], i < 13)) { TWI_Stop(); return false; }
	TWI_Stop();
	for (uint8_t i = 0; i < 7; i++) raw[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
	return true;
}

// Returns false if the MPU-6050 does not answer.
static bool IMU_Init(void)
{
	TWSR = 0x00;
	TWBR = 72;                              // 100 kHz
	TWCR = (1 << TWEN);
	_delay_ms(100);
	mpu_ok = MPU_Write(0x6B, 0x01) &&       // wake up, PLL on X gyro
	         MPU_Write(0x1A, 0x03) &&       // DLPF 44 Hz (filters fan vibration)
	         MPU_Write(0x1B, 0x08) &&       // gyro +-500 deg/s
	         MPU_Write(0x1C, 0x00) &&       // accel +-2 g
	         MPU_Write(0x19, 0x09);         // 100 Hz sample rate
	return mpu_ok;
}

// Measures the gyro bias. The craft must be STILL (~1.5 s).
bool IMU_CalibrateGyro(void)
{
	int16_t raw[7];
	float s[3] = { 0.0f, 0.0f, 0.0f };
	uint16_t n = 0;
	for (uint16_t i = 0; i < CAL_SAMPLES; i++) {
		if (MPU_ReadRaw(raw)) {
			s[0] += raw[4]; s[1] += raw[5]; s[2] += raw[6];
			n++;
		}
		_delay_ms(5);
	}
	if (n == 0) return false;
	for (uint8_t k = 0; k < 3; k++) gyro_bias[k] = s[k] / (float)n;
	return true;
}

// Reads all IMU values in regular units. Returns false on an I2C error
// (d is then left unchanged). Takes ~1.7 ms.
bool IMU_Read(imu_t *d)
{
	int16_t raw[7];
	if (!mpu_ok || !MPU_ReadRaw(raw)) return false;
	const float a = GRAVITY / ACC_LSB_PER_G;
	d->ax = (float)raw[0] * a;
	d->ay = (float)raw[1] * a;
	d->az = (float)raw[2] * a;
	d->temp_c = (float)raw[3] / 340.0f + 36.53f;
	d->gx = ((float)raw[4] - gyro_bias[0]) / GYRO_LSB_PER_DPS;
	d->gy = ((float)raw[5] - gyro_bias[1]) / GYRO_LSB_PER_DPS;
	d->gz = ((float)raw[6] - gyro_bias[2]) / GYRO_LSB_PER_DPS;

	// Yaw: integrate gz over the real time since the previous read, so it
	// stays right whatever the loop speed. Call IMU_Read() at least every
	// ~100 ms or fast turns are integrated with a coarse step.
	uint32_t now = T1_Ticks();
	if (yaw_started) {
		float dt = (float)(now - yaw_t_last) * 0.5e-6f;      // s
		if (dt > 0.2f) dt = 0.2f;                            // long pause: limit the jump
		yaw_deg += d->gz * dt;
	}
	yaw_t_last = now;
	yaw_started = true;
	d->yaw_deg = yaw_deg;
	return true;
}

// Keeps the yaw integrating (one IMU read). Yaw is only updated when the IMU
// is read, so any long wait must keep calling this.
static void Yaw_Keep(void)
{
	imu_t d;
	IMU_Read(&d);
}

// Delay that keeps the yaw up to date. Use it instead of _delay_ms() in the
// main loop: during a plain _delay_ms() turns are not counted in the yaw.
void Wait_ms(uint16_t ms)
{
	uint32_t t0 = millis();
	while ((uint32_t)(millis() - t0) < ms) Yaw_Keep();
}

typedef enum {
	CRUISE,
	SLOWING,
	SCAN,
	TURN,
	FINISH,
} state_t;

static volatile float cmd_servo = 0.0f;

/* ============================================================
   MAIN
   ============================================================ */
int main(void)
{
	cli();
	DDRB |= (1 << FINISH_LED);
	UART_Init();
	Lift_Init();
	Thrust_Init();
	Servo_Init();
	US_Init();                             // also starts Timer2 (1 ms)
	sei();

	Lift_Set(false);
	Thrust_SetPWM(0);
	Servo_SetAngle(0.0f);

	UART_Puts("\r\nTEST MANUAL\r\n");
	if (!IMU_Init()) UART_Puts("MPU-6050 NOT FOUND\r\n");
	UART_Puts("Calibrating gyro, keep still...\r\n");
	IMU_CalibrateGyro();
	IMU_ResetYaw();                         // yaw = 0 deg: the way the craft points now
	UART_Puts("Ready\r\n");
	
	Lift_Set(true);
	Thrust_SetPWM(255U);

	// Latest sensor values, refreshed at the top of every loop.
	imu_t imu = { 0, 0, 0, 0, 0, 0, 0, 0 };
	bool imu_ok = false;
	float us_cm = US_OUT_OF_RANGE;
	

	const uint16_t LOOP_DELAY_MS = 20;      // loop period (~50 Hz)
	const uint16_t PRINT_MS = 100;          // serial print period
	uint32_t t_print = millis();

	state_t current_state = CRUISE;
	int turn_direction = 1;

	while (1) {
		/* ---- refresh the values ---- */
		imu_ok = IMU_Read(&imu);            // keeps the last values on an error
		us_cm = US_ReadCm();

		switch(current_state) {
			case CRUISE:
				if (us_cm <= STOP_CRUISE_CM) {
					Lift_Set(false);
					Thrust_SetPWM(0);
					Wait_ms(2500);
					current_state = SCAN;
				}
				else {
					Lift_Set(true);                 // lift and thrust always 100 % in cruise
					Thrust_SetPWM(255U);
					if (imu_ok) Servo_SetAngle(imu.yaw_deg - cmd_servo);
				}
				break;
			case SLOWING:
			/*
				// Print every PRINT_MS only: the loop runs every ~2 ms and
				// 9600 baud sends ~1 char/ms, so printing every loop fills
				// the buffer and the lines get cut ("yayaya...").
				// yaw in 0.1 deg, ax / ay in cm/s^2 (100 = 1 m/s^2).
				if ((uint32_t)(millis() - t_print) >= PRINT_MS) {
					t_print = millis();
					UART_Printf("yaw=%d ax=%d ay=%d\r\n",
					            (int)(imu.yaw_deg * 10.0f),
					            (int)(imu.ax * 100.0f), (int)(imu.ay * 100.0f));
				}
				*/
				if (imu.ax < 0.3f) {
					current_state = SCAN;
				}
				break;
			case SCAN: {
				if (us_cm > 50) {
					Servo_SetAngle(imu.yaw_deg - cmd_servo);
					Lift_Set(true);
					Wait_ms(2000);
					Thrust_SetPWM(255U);
					Wait_ms(1000);
					Lift_Set(false);
					Thrust_SetPWM(0);
				}
				else {
					Servo_SetAngle(-SERVO_MAX_DEG);
					float minus_dist = US_ReadFreshCm(400);    // ~90 deg move
					Servo_SetAngle(SERVO_MAX_DEG);
					float plus_dist = US_ReadFreshCm(800);     // 180 deg move
					
					UART_Printf("Minu Dist %d\r\n", (int)(minus_dist * 10));
					UART_Printf("PLus Dist %d\r\n", (int)(plus_dist * 10));
					

					if (minus_dist <= 50 && plus_dist <= 50) {
						current_state = FINISH;
					}
					else {
						turn_direction = minus_dist > plus_dist ? -1 : 1;
						current_state = TURN;
					}
				}
				break;
			}
			case TURN:
				Lift_Set(true);
				Servo_SetAngle(turn_direction * 80.0f);
				Wait_ms(250);
				Thrust_SetPWM(255U);
				Wait_ms(2500);

				// New straight heading = old heading + or - 180 deg (on the side
				// the craft turned to). Same yaw, no recalibration: CRUISE then
				// steers to hold it. Lift and thrust stay on to keep going.
				IMU_Read(&imu);
				cmd_servo += (imu.yaw_deg > cmd_servo) ? 180.0f : -180.0f;
				current_state = CRUISE;
				break;
			case FINISH:
				Lift_Set(false);
				Thrust_SetPWM(0);
				PORTB |= (1 << FINISH_LED);
				break;
		}

		// _delay_ms(LOOP_DELAY_MS);
	}
}
