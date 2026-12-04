/*
 * ENGR290 - Team 11 - Autonomous hovercraft (Design 3)
 *
 * Hardware
 *   Hull     : rounded rectangle, bag skirt
 *   Lift fan : Delta AFB1212SH          -> PD4 (MOSFET, on/off, software PWM)
 *   Thrust   : Sunon MEC0251V1-000U-A99 -> PD6 / OC0A (MOSFET, hardware PWM)
 *              mounted on the steering servo (vectored thrust)
 *   Servo    : HS-311                   -> PB1 / OC1A (P9)
 *   IR       : Sharp GP2Y0A21YK0F       -> PC1 / ADC1 (P8)
 *              fixed on the side of the thrust fan, so it ROTATES WITH THE SERVO
 *              (servo centred = looking straight ahead)
 *   IMU      : MPU-6050                 -> SDA PC4 / SCL PC5 (P7)
 *   Battery  : LiPo 350 mAh packs
 *
 * Run (exit / bar detection intentionally not implemented yet)
 *   1. Fans off, craft still: calibrate gyro + accelerometer bias.
 *   2. Lift on, wait for the skirt to inflate.
 *   3. Lane 1..4: drive straight, holding the heading with the gyro
 *      (PID on yaw) and cancelling side drift with the accelerometer.
 *   4. End wall seen by the IR (or wall impact seen by the IMU):
 *      U-turn = turn 90 deg in place, cross to the next lane, turn 90 deg.
 *      Turn direction alternates (serpentine track).
 *   5. End of lane 4: stop.
 *
 * Timer usage
 *   Timer0 : fast PWM on OC0A (thrust fan)
 *   Timer1 : 50 Hz servo PWM on OC1A
 *   Timer2 : 1 ms time base + software PWM of the lift fan on PD4
 */

#define F_CPU 16000000UL

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <math.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <util/atomic.h>

/* ============================================================
   APPLICATION MODE
   0 = competition run
   1 = bench test: fans OFF, servo performs heading hold, IR + IMU
       printed. Use it to check every sign below before running.
   ============================================================ */
#define APP_MODE                0

/* ============================================================
   PINS
   ============================================================ */
#define LIFT_FAN_PIN            PD4
#define THRUST_FAN_PIN          PD6     // OC0A
#define SERVO_PIN               PB1     // OC1A
#define IR_ADC_CHANNEL          1       // PC1 / ADC1 (P8). Use 0 if wired to A0.

/* ============================================================
   SIGNS / ORIENTATION  (check with APP_MODE 1)
   Convention used in this file: positive yaw = nose turns LEFT
   (counter-clockwise seen from above).
   ============================================================ */
// Rotate the craft LEFT by hand: printed yaw must INCREASE.
// If it decreases, set to -1.
#define GYRO_Z_SIGN             1

// In APP_MODE 1, rotate the craft LEFT by hand: the fan must move so that
// its thrust would turn the craft back RIGHT. If it moves the wrong way,
// flip this sign.
#define SERVO_DIR               1

// Accelerometer axis pointing to the LEFT of the craft:
// 0 = ax, 1 = ay, 2 = az ; sign +1 / -1.
// Tilt the craft so its left side goes DOWN: printed a_lat must become positive.
#define ACC_LAT_AXIS            1
#define ACC_LAT_SIGN            1
// Axis pointing FORWARD (used for wall-impact detection only).
#define ACC_FWD_AXIS            0
#define ACC_FWD_SIGN            1

// 0: HIGH on PD4 turns the lift fan on. 1: LOW turns it on.
#define INVERT_LIFT_FAN         0

/* ============================================================
   FAN POWER
   The fans are 12 V parts (13.8 V max). With 2 x 2S in series (4S,
   up to 16.8 V) the duty must be limited: 200/255 * 16.8 V = 13.2 V.
   With a 3S pack (12.6 V max) these can be raised to 255.
   ============================================================ */
#define LIFT_PWM                200U
#define THRUST_CRUISE_PWM       200U    // straight lanes
#define THRUST_APPROACH_PWM     120U    // end wall in IR range: slow down
#define THRUST_TURN_PWM         200U    // turning in place (fan at 90 deg)
#define THRUST_CROSS_PWM        150U    // crossing to the next lane
#define THRUST_MAX_PWM          210U

/* ============================================================
   SERVO (HS-311: 600..2400 us = 0..180 deg, 10 us / deg)
   ============================================================ */
#define SERVO_CENTER_US         1500
#define SERVO_US_PER_DEG        10
#define SERVO_TRIM_DEG          0.0f    // adjust so the fan pushes straight
#define SERVO_MAX_DEG           85.0f   // mechanical limit used while turning
#define SERVO_CRUISE_MAX_DEG    35.0f   // limit while driving straight

/* ============================================================
   HEADING CONTROL (servo deflection in deg)
   ============================================================ */
#define KP_YAW                  2.0f    // deg servo / deg heading error
#define KD_YAW                  0.40f   // deg servo / (deg/s) yaw rate
#define KI_YAW                  0.60f   // deg servo / (deg*s) (lift fan torque)
#define I_MAX_DEG               15.0f   // integral clamp (servo deg)

// Side-drift cancellation: aim slightly into the drift.
#define LAT_CORR_ENABLE         1
#define K_LAT_DEG_PER_MPS       40.0f   // heading offset per m/s of side speed
#define LAT_MAX_DEG             12.0f
#define LAT_LEAK_TAU_S          1.5f    // leaky integrator (kills accel drift)
#define LAT_DEADBAND_G          0.03f
#define LAT_SETTLE_MS           600U    // ignore after a turn

/* ============================================================
   U-TURN
   ============================================================ */
#define FIRST_TURN_LEFT         1       // 1: first U-turn to the left, 0: right
#define NUM_LANES               4
#define TURN_DONE_DEG           12.0f   // turn finished when |error| below
#define TURN_TIMEOUT_MS         4000U
#define CROSS_MIN_MS            500U
#define CROSS_MAX_MS            3000U

/* ============================================================
   IR THRESHOLDS (distance seen BY THE SENSOR, in cm)
   The sensor sits beside the thrust fan at the back, so these include
   the distance between the sensor and the bow. Tune on the track.
   GP2Y0A21: valid 10..80 cm.
   ============================================================ */
#define IR_APPROACH_CM          75.0f   // start slowing down
#define IR_END_WALL_CM          50.0f   // start the U-turn
#define IR_CROSS_DONE_CM        48.0f   // far wall of next lane: 2nd 90 deg
#define IR_CONFIRM_COUNT        3       // consecutive readings required
#define IR_VALID_MAX_DEFL_DEG   12.0f   // ignore IR when fan turned more
#define LANE_MIN_MS             1500U   // no end-wall check right after a turn

// Wall impact backup (IMU): forward deceleration spike.
#define IMPACT_DETECT_ENABLE    1
#define IMPACT_G                0.60f

/* ============================================================
   TIMING
   ============================================================ */
#define LOOP_MS                 10U
#define DT_S                    0.010f
#define START_DELAY_MS          2000U   // after reset, before calibration
#define LIFT_SPOOL_MS           1500U
#define FINISH_LIFT_OFF_MS      1500U
#define TELEMETRY_MS            100U

/* ============================================================
   IMU
   ============================================================ */
#define MPU_ADDR                0x68
#define ACC_LSB_PER_G           16384.0f    // +-2 g
#define GYRO_LSB_PER_DPS        65.5f       // +-500 deg/s
#define GYRO_DEADBAND_DPS       0.25f
#define CAL_SAMPLES             300U
#define TWI_TIMEOUT             20000U
#define GRAVITY                 9.80665f

/* ============================================================
   IR SENSOR (GP2Y0A21YK0F)
   d[cm] = 29.988 * V^-1.173  (datasheet curve fit, 10..80 cm)
   ============================================================ */
#define ADC_VREF                5.0f
#define IR_FIT_A                29.988f
#define IR_FIT_B                (-1.173f)
#define IR_MIN_CM               10.0f
#define IR_MAX_CM               80.0f
#define IR_NONE_CM              99.0f       // nothing in range
#define IR_MEDIAN_N             5

/* ============================================================
   UART
   ============================================================ */
#define UART_BAUD               57600UL     // U2X: 0.8 % error at 16 MHz
#define UBRR_VALUE              ((F_CPU / (8UL * UART_BAUD)) - 1UL)
#define TX_BUF_SIZE             128U        // power of two

/* ============================================================
   TYPES & GLOBALS
   ============================================================ */
typedef enum {
	ST_SPOOL = 0,
	ST_CRUISE,
	ST_TURN1,
	ST_CROSS,
	ST_TURN2,
	ST_FINISH,
	ST_DONE
} state_t;

typedef struct {
	float yaw_deg;      // continuous (not wrapped), + = left
	float rate_dps;     // + = turning left
	float a_lat_g;      // + = accelerating to the left
	float a_fwd_g;
	float v_lat_mps;    // leaky estimate, + = drifting left
} imu_t;

static volatile uint32_t ms_ticks = 0;
static volatile uint16_t ms_frac = 0;
static volatile uint8_t lift_duty = 0;

static bool mpu_ok = false;
static float gyro_bias_z = 0.0f;
static float acc_bias_lat = 0.0f;
static float acc_bias_fwd = 0.0f;
static imu_t imu;

static float ir_buf[IR_MEDIAN_N];
static uint8_t ir_idx = 0;
static float ir_cm = IR_NONE_CM;

static float servo_cmd_deg = 0.0f;  // + = turn left
static float yaw_integral = 0.0f;

/* ============================================================
   UART (interrupt driven TX so telemetry never stalls the loop)
   ============================================================ */
static volatile char tx_buf[TX_BUF_SIZE];
static volatile uint8_t tx_head = 0, tx_tail = 0;

static void UART_Init(void)
{
	UBRR0H = (uint8_t)(UBRR_VALUE >> 8);
	UBRR0L = (uint8_t)UBRR_VALUE;
	UCSR0A = (1 << U2X0);
	UCSR0B = (1 << TXEN0) | (1 << RXEN0);
	UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

ISR(USART_UDRE_vect)
{
	if (tx_head == tx_tail) {
		UCSR0B &= ~(1 << UDRIE0);
		return;
	}
	UDR0 = tx_buf[tx_tail];
	tx_tail = (uint8_t)((tx_tail + 1U) & (TX_BUF_SIZE - 1U));
}

static void UART_Puts(const char *s)
{
	while (*s) {
		uint8_t next = (uint8_t)((tx_head + 1U) & (TX_BUF_SIZE - 1U));
		if (next == tx_tail) break;     // buffer full: drop the rest
		tx_buf[tx_head] = *s++;
		tx_head = next;
	}
	UCSR0B |= (1 << UDRIE0);
}

/* ============================================================
   TIMER2: 1 ms time base + lift fan software PWM
   Fast PWM, prescaler 64 -> overflow every 1.024 ms (976 Hz).
   ============================================================ */
static inline void LiftPin(bool on)
{
#if INVERT_LIFT_FAN
	on = !on;
#endif
	if (on) PORTD |=  (1 << LIFT_FAN_PIN);
	else    PORTD &= ~(1 << LIFT_FAN_PIN);
}

ISR(TIMER2_OVF_vect)
{
	ms_ticks++;
	ms_frac += 24U;                 // 1.024 ms per overflow
	if (ms_frac >= 1000U) {
		ms_frac -= 1000U;
		ms_ticks++;
	}
	if (lift_duty > 0U) LiftPin(true);
}

ISR(TIMER2_COMPB_vect)
{
	if (lift_duty < 255U) LiftPin(false);
}

static void Timer2_Init(void)
{
	DDRD |= (1 << LIFT_FAN_PIN);
	LiftPin(false);
	TCCR2A = (1 << WGM21) | (1 << WGM20);   // fast PWM, OC2x disconnected
	TCCR2B = (1 << CS22);                   // /64
	OCR2B = 0;
	TIMSK2 = (1 << TOIE2) | (1 << OCIE2B);
}

static uint32_t millis(void)
{
	uint32_t m;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { m = ms_ticks; }
	return m;
}

static void Delay_ms(uint32_t ms)
{
	uint32_t t0 = millis();
	while ((uint32_t)(millis() - t0) < ms) {}
}

static void Lift_Set(uint8_t duty)
{
	lift_duty = duty;
	OCR2B = duty;
	if (duty == 0U) LiftPin(false);
}

/* ============================================================
   TIMER0: thrust fan PWM on OC0A (PD6), ~976 Hz
   ============================================================ */
static void Thrust_Init(void)
{
	DDRD |= (1 << THRUST_FAN_PIN);
	PORTD &= ~(1 << THRUST_FAN_PIN);
	TCCR0A = (1 << WGM01) | (1 << WGM00);   // fast PWM, output off for now
	TCCR0B = (1 << CS01) | (1 << CS00);     // /64
	OCR0A = 0;
}

static void Thrust_Set(uint8_t pwm)
{
	if (pwm > THRUST_MAX_PWM) pwm = THRUST_MAX_PWM;
	if (pwm == 0U) {
		// Disconnect OC0A: fast PWM with OCR0A = 0 still emits a spike.
		TCCR0A &= ~(1 << COM0A1);
		PORTD &= ~(1 << THRUST_FAN_PIN);
	} else {
		OCR0A = pwm;
		TCCR0A |= (1 << COM0A1);
	}
}

/* ============================================================
   TIMER1: servo, 50 Hz, 0.5 us resolution
   ============================================================ */
static void Servo_Init(void)
{
	DDRB |= (1 << SERVO_PIN);
	ICR1 = 39999;                                   // 20 ms
	TCCR1A = (1 << COM1A1) | (1 << WGM11);
	TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);  // /8
	OCR1A = SERVO_CENTER_US * 2;
}

// deg > 0 => thrust turns the craft LEFT
static void Servo_Set(float deg, float limit)
{
	if (deg >  limit) deg =  limit;
	if (deg < -limit) deg = -limit;
	servo_cmd_deg = deg;

	float a = (float)SERVO_DIR * deg + SERVO_TRIM_DEG;
	if (a >  90.0f) a =  90.0f;
	if (a < -90.0f) a = -90.0f;
	float us = (float)SERVO_CENTER_US + a * (float)SERVO_US_PER_DEG;
	OCR1A = (uint16_t)(us * 2.0f);
}

/* ============================================================
   ADC + IR
   ============================================================ */
static void ADC_Init(void)
{
	DDRC &= ~(1 << IR_ADC_CHANNEL);
	DIDR0 = (1 << IR_ADC_CHANNEL);
	ADMUX = (1 << REFS0) | (IR_ADC_CHANNEL & 0x0F);     // AVcc ref, right adjusted
	ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);  // 125 kHz
}

static uint16_t ADC_Read(void)
{
	ADCSRA |= (1 << ADSC);
	while (ADCSRA & (1 << ADSC)) {}
	return ADC;                                          // 10 bit
}

static float IR_RawToCm(uint16_t raw)
{
	float v = (float)raw * (ADC_VREF / 1023.0f);
	if (v < 0.35f) return IR_NONE_CM;                    // beyond 80 cm
	float d = IR_FIT_A * powf(v, IR_FIT_B);
	if (d < IR_MIN_CM) d = IR_MIN_CM;
	if (d > IR_MAX_CM) d = IR_NONE_CM;
	return d;
}

static float Median5(const float *in)
{
	float s[IR_MEDIAN_N];
	for (uint8_t i = 0; i < IR_MEDIAN_N; i++) s[i] = in[i];
	for (uint8_t i = 1; i < IR_MEDIAN_N; i++) {
		float k = s[i];
		int8_t j = (int8_t)i - 1;
		while (j >= 0 && s[j] > k) { s[j + 1] = s[j]; j--; }
		s[j + 1] = k;
	}
	return s[IR_MEDIAN_N / 2];
}

// Called every loop (10 ms). The sensor itself updates every ~38 ms;
// the median removes the spikes it produces between updates.
static void IR_Update(void)
{
	uint16_t sum = 0;
	for (uint8_t i = 0; i < 4; i++) sum += ADC_Read();
	ir_buf[ir_idx] = IR_RawToCm((uint16_t)(sum / 4U));
	ir_idx = (uint8_t)((ir_idx + 1U) % IR_MEDIAN_N);
	ir_cm = Median5(ir_buf);
}

// The IR rotates with the fan: only trust it as "straight ahead" when the
// fan is almost centred, and project it on the heading.
static bool IR_ForwardCm(float *out)
{
	if (fabsf(servo_cmd_deg) > IR_VALID_MAX_DEFL_DEG) return false;
	if (ir_cm >= IR_NONE_CM) { *out = IR_NONE_CM; return true; }
	*out = ir_cm * cosf(servo_cmd_deg * 0.0174533f);
	return true;
}

/* ============================================================
   TWI + MPU-6050 (all waits have timeouts)
   ============================================================ */
static void TWI_Init(void)
{
	TWSR = 0x00;
	TWBR = 72;                       // 100 kHz (14-byte read ~1.7 ms)
	TWCR = (1 << TWEN);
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

// acc[0..2] = ax, ay, az ; gz
static bool MPU_Read(int16_t acc[3], int16_t *gz)
{
	uint8_t b[14];
	if (!TWI_Start(MPU_ADDR << 1) || !TWI_Write(0x3B) ||
	    !TWI_Start((MPU_ADDR << 1) | 1)) {
		TWI_Stop();
		return false;
	}
	for (uint8_t i = 0; i < 14; i++) {
		if (!TWI_Read(&b[i], i < 13)) { TWI_Stop(); return false; }
	}
	TWI_Stop();
	acc[0] = (int16_t)((b[0] << 8) | b[1]);
	acc[1] = (int16_t)((b[2] << 8) | b[3]);
	acc[2] = (int16_t)((b[4] << 8) | b[5]);
	*gz    = (int16_t)((b[12] << 8) | b[13]);
	return true;
}

static void MPU_Init(void)
{
	_delay_ms(100);
	mpu_ok = MPU_Write(0x6B, 0x01) &&   // wake, PLL on X gyro
	         MPU_Write(0x1A, 0x03) &&   // DLPF 44 Hz (filters fan vibration)
	         MPU_Write(0x1B, 0x08) &&   // gyro +-500 deg/s
	         MPU_Write(0x1C, 0x00) &&   // accel +-2 g
	         MPU_Write(0x19, 0x09);     // 100 Hz
}

// Craft must be still with the fans OFF.
static void MPU_Calibrate(void)
{
	int16_t a[3], gz;
	float sg = 0.0f, sl = 0.0f, sf = 0.0f;
	uint16_t n = 0;

	for (uint16_t i = 0; i < CAL_SAMPLES; i++) {
		if (MPU_Read(a, &gz)) {
			sg += (float)gz;
			sl += (float)a[ACC_LAT_AXIS];
			sf += (float)a[ACC_FWD_AXIS];
			n++;
		}
		_delay_ms(5);
	}
	if (n == 0) { mpu_ok = false; return; }
	gyro_bias_z  = sg / (float)n;
	acc_bias_lat = sl / (float)n;
	acc_bias_fwd = sf / (float)n;

	imu.yaw_deg = 0.0f;
	imu.rate_dps = 0.0f;
	imu.v_lat_mps = 0.0f;
}

static void IMU_Update(void)
{
	int16_t a[3], gz;
	if (!mpu_ok || !MPU_Read(a, &gz)) return;

	float rate = (float)GYRO_Z_SIGN * ((float)gz - gyro_bias_z) / GYRO_LSB_PER_DPS;
	if (fabsf(rate) < GYRO_DEADBAND_DPS) rate = 0.0f;
	imu.rate_dps = rate;
	imu.yaw_deg += rate * DT_S;

	// Bias removal also removes the static gravity component due to tilt.
	imu.a_lat_g = (float)ACC_LAT_SIGN * ((float)a[ACC_LAT_AXIS] - acc_bias_lat) / ACC_LSB_PER_G;
	imu.a_fwd_g = (float)ACC_FWD_SIGN * ((float)a[ACC_FWD_AXIS] - acc_bias_fwd) / ACC_LSB_PER_G;

	float al = imu.a_lat_g;
	if (fabsf(al) < LAT_DEADBAND_G) al = 0.0f;
	// Leaky integrator: v' = a - v/tau  (accelerometer drift cannot build up)
	imu.v_lat_mps += (al * GRAVITY - imu.v_lat_mps / LAT_LEAK_TAU_S) * DT_S;
}

/* ============================================================
   HEADING CONTROL
   ============================================================ */
// Returns the servo command (deg, + = turn left).
static float Heading_Control(float target_deg, bool use_lat, bool integrate)
{
	float target = target_deg;

#if LAT_CORR_ENABLE
	if (use_lat) {
		// Drifting left (v > 0) -> aim slightly right (negative offset).
		float off = -K_LAT_DEG_PER_MPS * imu.v_lat_mps;
		if (off >  LAT_MAX_DEG) off =  LAT_MAX_DEG;
		if (off < -LAT_MAX_DEG) off = -LAT_MAX_DEG;
		target += off;
	}
#else
	(void)use_lat;
#endif

	float err = target - imu.yaw_deg;

	if (integrate) {
		yaw_integral += KI_YAW * err * DT_S;
		if (yaw_integral >  I_MAX_DEG) yaw_integral =  I_MAX_DEG;
		if (yaw_integral < -I_MAX_DEG) yaw_integral = -I_MAX_DEG;
	}

	return KP_YAW * err - KD_YAW * imu.rate_dps + (integrate ? yaw_integral : 0.0f);
}

/* ============================================================
   TELEMETRY
   ============================================================ */
static const char *const STATE_NAME[] = {
	"SPOOL", "CRUISE", "TURN1", "CROSS", "TURN2", "FINISH", "DONE"
};

static void Telemetry(state_t st, uint8_t lane, float target)
{
	char buf[96];
	snprintf(buf, sizeof(buf),
	         "%s L%u yaw=%d tgt=%d r=%d srv=%d ir=%d vlat=%d alat=%d afwd=%d\r\n",
	         STATE_NAME[st], (unsigned)(lane + 1U),
	         (int)(imu.yaw_deg * 10.0f), (int)(target * 10.0f),
	         (int)imu.rate_dps, (int)servo_cmd_deg, (int)ir_cm,
	         (int)(imu.v_lat_mps * 100.0f),
	         (int)(imu.a_lat_g * 100.0f), (int)(imu.a_fwd_g * 100.0f));
	UART_Puts(buf);
}

/* ============================================================
   MAIN
   ============================================================ */
int main(void)
{
	cli();
	UART_Init();
	Timer2_Init();
	Thrust_Init();
	Servo_Init();
	ADC_Init();
	TWI_Init();
	sei();

	Lift_Set(0);
	Thrust_Set(0);
	Servo_Set(0.0f, SERVO_MAX_DEG);
	for (uint8_t i = 0; i < IR_MEDIAN_N; i++) ir_buf[i] = IR_NONE_CM;

	UART_Puts("\r\nENGR290 T11 boot\r\n");
	Delay_ms(START_DELAY_MS);

	MPU_Init();
	UART_Puts("Calibrating IMU, keep still...\r\n");
	MPU_Calibrate();
	if (!mpu_ok) {
		// Without the gyro the craft cannot hold a heading or turn 180 deg.
		UART_Puts("MPU-6050 NOT FOUND - halted\r\n");
		while (1) {}
	}
	UART_Puts("IMU ready\r\n");

#if APP_MODE == 1
	/* ---------------- BENCH TEST ---------------- */
	uint32_t t_loop = millis(), t_tel = t_loop;
	while (1) {
		uint32_t now = millis();
		if ((uint32_t)(now - t_loop) >= LOOP_MS) {
			t_loop += LOOP_MS;
			IMU_Update();
			IR_Update();
			Servo_Set(Heading_Control(0.0f, false, false), SERVO_MAX_DEG);
		}
		if ((uint32_t)(now - t_tel) >= 250U) {
			t_tel = now;
			Telemetry(ST_SPOOL, 0, 0.0f);
		}
	}
#else
	/* ---------------- COMPETITION RUN ---------------- */
	state_t st = ST_SPOOL;
	uint8_t lane = 0;
	bool turn_left = (FIRST_TURN_LEFT != 0);
	float lane_heading = 0.0f;      // heading of the current lane
	float target = 0.0f;            // current heading set point
	uint8_t confirm = 0;

	Lift_Set(LIFT_PWM);
	uint32_t t_state = millis();
	uint32_t t_loop = t_state, t_tel = t_state;

	while (1) {
		uint32_t now = millis();
		if ((uint32_t)(now - t_loop) < LOOP_MS) continue;
		t_loop += LOOP_MS;
		if ((uint32_t)(now - t_loop) > 5U * LOOP_MS) t_loop = now;  // resync

		IMU_Update();
		IR_Update();

		uint32_t in_state = now - t_state;
		float fwd_cm = IR_NONE_CM;
		bool fwd_ok = IR_ForwardCm(&fwd_cm);
		float servo = 0.0f;
		float limit = SERVO_CRUISE_MAX_DEG;
		uint8_t thrust = 0;

		switch (st) {
		case ST_SPOOL:
			// Let the skirt inflate before pushing.
			target = lane_heading;
			thrust = 0;
			servo = 0.0f;
			if (in_state >= LIFT_SPOOL_MS) {
				st = ST_CRUISE; t_state = now; confirm = 0;
				yaw_integral = 0.0f;
				imu.v_lat_mps = 0.0f;
			}
			break;

		case ST_CRUISE: {
			target = lane_heading;
			bool lat = in_state > LAT_SETTLE_MS;
			servo = Heading_Control(target, lat, true);
			thrust = THRUST_CRUISE_PWM;
			if (fwd_ok && fwd_cm < IR_APPROACH_CM) thrust = THRUST_APPROACH_PWM;

			bool wall = false;
			if (in_state > LANE_MIN_MS) {
				if (fwd_ok && fwd_cm < IR_END_WALL_CM) {
					if (++confirm >= IR_CONFIRM_COUNT) wall = true;
				} else if (fwd_ok) {
					confirm = 0;
				}
#if IMPACT_DETECT_ENABLE
				if (imu.a_fwd_g < -IMPACT_G) {
					wall = true;
					UART_Puts("Impact\r\n");
				}
#endif
			}

			if (wall) {
				confirm = 0;
				if (lane >= NUM_LANES - 1U) {
					st = ST_FINISH;
				} else {
					target = lane_heading + (turn_left ? 90.0f : -90.0f);
					st = ST_TURN1;
				}
				t_state = now;
			}
			break;
		}

		case ST_TURN1:
		case ST_TURN2:
			// Turn in place: fan swung to the side, PD only (no integral).
			limit = SERVO_MAX_DEG;
			servo = Heading_Control(target, false, false);
			thrust = THRUST_TURN_PWM;
			if (fabsf(target - imu.yaw_deg) < TURN_DONE_DEG || in_state > TURN_TIMEOUT_MS) {
				if (st == ST_TURN1) {
					st = ST_CROSS;
				} else {
					lane++;
					lane_heading = target;
					turn_left = !turn_left;     // serpentine track
					yaw_integral = 0.0f;
					imu.v_lat_mps = 0.0f;
					st = ST_CRUISE;
				}
				t_state = now;
				confirm = 0;
			}
			break;

		case ST_CROSS: {
			// Facing across the track: move to the centre of the next lane.
			servo = Heading_Control(target, false, false);
			thrust = THRUST_CROSS_PWM;
			bool crossed = in_state > CROSS_MAX_MS;     // timeout fallback
			if (in_state > CROSS_MIN_MS) {
				if (fwd_ok && fwd_cm < IR_CROSS_DONE_CM) {
					if (++confirm >= IR_CONFIRM_COUNT) crossed = true;
				} else if (fwd_ok) {
					confirm = 0;
				}
			}
			if (crossed) {
				target += (turn_left ? 90.0f : -90.0f);
				st = ST_TURN2;
				t_state = now;
				confirm = 0;
			}
			break;
		}

		case ST_FINISH:
			thrust = 0;
			servo = 0.0f;
			if (in_state > FINISH_LIFT_OFF_MS) {
				Lift_Set(0);
				st = ST_DONE;
				UART_Puts("Finished\r\n");
			}
			break;

		case ST_DONE:
		default:
			thrust = 0;
			servo = 0.0f;
			break;
		}

		Servo_Set(servo, limit);
		Thrust_Set(thrust);

		if ((uint32_t)(now - t_tel) >= TELEMETRY_MS) {
			t_tel = now;
			Telemetry(st, lane, target);
		}
	}
#endif
	return 0;
}
