/*
 * ENGR290 - Team 11 - U-TURN TEST
 *
 * Makes one full 180 deg turn at the end of a lane, to whichever side is open,
 * then drives down the next lane and stops before its end wall.
 *
 *   1. On the floor, fans off: IMU calibration, then the IR (which turns with
 *      the fan) looks left and right to MEASURE the lane width.
 *   2. Drive straight (gyro heading hold + drift correction) and stop just
 *      before the end wall (predicted braking, learned deceleration).
 *   3. Stopped on the floor: look left and right. The side with more room is
 *      the opening to the next lane -> turn direction.
 *   4. Turn 90 deg in place (ends on the gyro angle).
 *   5. Cross until the craft centre is on the centre of the next lane
 *      (ends on the IR distance to the far wall, computed from the measured
 *      lane width).
 *   6. Turn 90 deg in place again, then drive the new lane and stop.
 *
 * No timeouts: every step ends on a measurement. Only physical measurements
 * of the craft are needed (GEOMETRY below).
 *
 * Stuck recovery: if a turn stops making angle progress, or a drive stops
 * getting closer to what the IR sees, the craft brakes and keeps looking for
 * an opening: it sweeps the IR across the front, turns toward the opening
 * closest to the direction it wanted, moves into it a little and retries.
 * If nothing is open it rotates 90 deg and searches again, until it is free.
 *
 * Wiring (same as Full_Test): lift PD4 (on/off), thrust PD6/OC0A (PWM),
 * servo PB1/OC1A, IR GP2Y0A21 on A0 (mounted on the thrust fan, turns with
 * the servo), MPU-6050 on SDA/SCL. Serial 9600 baud.
 */

#define F_CPU 16000000UL

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <math.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/eeprom.h>
#include <util/delay.h>
#include <util/atomic.h>

/* ============================================================
   GEOMETRY (measure on the craft, in cm)
   ============================================================ */
#define AXIS_BEHIND_BOW_CM      37.0f   // servo axis -> front edge of the hull
#define AXIS_BEHIND_CENTER_CM   15.0f   // servo axis -> centre of the hull
#define IR_FACE_FROM_AXIS_CM    5.0f    // servo axis -> IR lens, along the beam
#define STOP_MARGIN_CM          3.0f    // wanted gap between bow and wall
#define IR_BEHIND_BOW_CM        (AXIS_BEHIND_BOW_CM - IR_FACE_FROM_AXIS_CM)

/* ============================================================
   PINS / SIGNS (same as Full_Test/main.cpp)
   ============================================================ */
#define LIFT_FAN_PIN            PD4
#define THRUST_FAN_PIN          PD6
#define SERVO_PIN               PB1
#define IR_ADC_CHANNEL          0
#define INVERT_LIFT_FAN         0

#define GYRO_Z_SIGN             1       // + yaw = nose LEFT
#define SERVO_DIR               (-1)
#define IR_BEAM_SIGN            (-1)    // rear pusher: turn-left cmd looks right
#define ACC_LAT_AXIS            1
#define ACC_LAT_SIGN            1
#define ACC_FWD_AXIS            0
#define ACC_FWD_SIGN            1

/* ============================================================
   FANS / SERVO
   ============================================================ */
#define THRUST_CRUISE_PWM       255U
#define THRUST_APPROACH_PWM     120U    // once the wall is in IR range
#define THRUST_TURN_PWM         255U    // turning in place
#define THRUST_CROSS_PWM        222U    // crossing to the next lane
#define CRUISE_AFTER_TURN       1       // 1: drive the new lane and stop

#define SERVO_CENTER_US         1500
#define SERVO_US_PER_DEG        10
#define SERVO_TRIM_DEG          0.0f
#define SERVO_CRUISE_MAX_DEG    35.0f
#define SERVO_MAX_DEG           85.0f

/* ============================================================
   TURN / SCAN
   ============================================================ */
#define TURN_DONE_DEG           5.0f    // turn finished: |error| below ...
#define TURN_DONE_RATE_DPS      15.0f   // ... and rotation almost stopped
#define SCAN_BEAM_DEG           85.0f   // IR pointed sideways
#define SCAN_SETTLE_MS          600U    // servo travel + sensor update
#define SCAN_SAMPLES            15
#define LANE_W_FALLBACK_CM      52.0f   // only if a wall is not seen at start

/* ============================================================
   STUCK DETECTION / OPENING SEARCH
   "Stuck" = no progress for a while (not a step timeout: the step keeps
   going as long as it progresses).
   ============================================================ */
#define STUCK_TURN_MS           1000U   // no angle progress while turning
#define STUCK_DRIVE_MS          1500U   // no distance progress while driving
#define PROGRESS_DEG            2.0f
#define PROGRESS_CM             2.0f
#define OPEN_MIN_CM             35.0f   // free distance (from servo axis) = opening
#define SWEEP_MAX_DEG           75.0f   // IR sweep -75..+75 deg around the nose
#define SWEEP_STEP_DEG          15.0f
#define SWEEP_SETTLE_MS         200U    // per 15 deg step
#define NUDGE_CM                15.0f   // move this far into the opening
#define NUDGE_PULSE_MS          400U    // opening beyond IR range: short push

#define DRIVE_STOPPED           0
#define DRIVE_STUCK             1

/* ============================================================
   HEADING CONTROL
   ============================================================ */
#define KP_YAW                  2.0f
#define KD_YAW                  0.40f
#define KI_YAW                  0.60f
#define I_MAX_DEG               15.0f
#define I_ZONE_DEG              10.0f

#define K_LAT_DEG_PER_MPS       40.0f
#define LAT_MAX_DEG             8.0f
#define LAT_LEAK_TAU_S          1.5f
#define LAT_DEADBAND_G          0.03f
#define LAT_SETTLE_MS           600U

/* ============================================================
   BRAKING MODEL  d_stop = v * BRAKE_LAG_S + v^2 / (2 * a_brake)
   a_brake is learned; the value below is only the first guess.
   ============================================================ */
#define BRAKE_A_DEFAULT         1.5f    // m/s^2
#define BRAKE_A_MIN             0.2f
#define BRAKE_A_MAX             8.0f
#define BRAKE_LAG_S             0.10f   // skirt collapse after lift off
#define STOPPED_SPEED_CMS       3.0f
#define STOPPED_RATE_DPS        5.0f
#define STOPPED_HOLD_MS         400U
#define EE_ADDR_MAGIC           ((uint8_t *)0)
#define EE_ADDR_BRAKE           ((float *)1)
#define EE_MAGIC                0xB7

#define IMPACT_G                0.60f   // backup if the IR misses the wall

/* ============================================================
   IR / IMU / TIMING
   ============================================================ */
#define ADC_VREF                4.8f
#define IR_FIT_A                29.988f
#define IR_FIT_B                (-1.173f)
#define IR_MIN_CM               10.0f
#define IR_MAX_CM               80.0f
#define IR_NONE_CM              99.0f
#define IR_MEDIAN_N             5
#define IR_VALID_MAX_BEAM_DEG   15.0f
#define SPEED_WINDOW            5       // samples (x 10 ms) for the derivative
#define SPEED_EMA               0.30f

#define MPU_ADDR                0x68
#define ACC_LSB_PER_G           16384.0f
#define GYRO_LSB_PER_DPS        65.5f
#define CAL_SAMPLES             300U
#define TWI_TIMEOUT             20000U
#define GRAVITY                 9.80665f

#define LOOP_MS                 10U
#define DT_S                    0.010f
#define START_DELAY_MS          2000U
#define LIFT_SPOOL_MS           1500U
#define HOVER_ZERO_MS           600U
#define TELEMETRY_MS            200U

#define UART_BAUD               9600UL
#define UBRR_VALUE              (((F_CPU + 4UL * UART_BAUD) / (8UL * UART_BAUD)) - 1UL)
#define TX_BUF_SIZE             128U

/* ============================================================
   GLOBALS
   ============================================================ */
typedef struct {
	float yaw_deg, rate_dps, a_lat_g, a_fwd_g, v_lat_mps;
} imu_t;

static volatile uint32_t ms_ticks = 0;
static bool mpu_ok = false;
static float gyro_bias_z = 0.0f, acc_bias_lat = 0.0f, acc_bias_fwd = 0.0f;
static imu_t imu;

static float ir_buf[IR_MEDIAN_N];
static uint8_t ir_idx = 0;
static float ir_cm = IR_NONE_CM;

static float servo_cmd_deg = 0.0f;  // + = turn left
static float yaw_integral = 0.0f;

static float ref_heading = 0.0f;    // axis the IR distance is projected on
static float fwd_cm = IR_NONE_CM;   // IR distance along ref_heading
static bool fwd_ok = false;
static float d_hist[SPEED_WINDOW + 1];
static uint8_t d_count = 0;
static float close_cms = 0.0f;      // closing speed toward the obstacle, cm/s

static float brake_a = BRAKE_A_DEFAULT;
static uint32_t t_next = 0, t_tel = 0;
static const char *phase = "BOOT";

/* ============================================================
   UART (interrupt driven)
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

static void UART_Puts(const char *s)
{
	while (*s) {
		uint8_t next = (uint8_t)((tx_head + 1U) & (TX_BUF_SIZE - 1U));
		if (next == tx_tail) break;
		tx_buf[tx_head] = *s++;
		tx_head = next;
	}
	UCSR0B |= (1 << UDRIE0);
}

/* ============================================================
   TIME BASE (Timer2, 1 ms)
   ============================================================ */
ISR(TIMER2_COMPA_vect) { ms_ticks++; }

static void Timer2_Init(void)
{
	TCCR2A = (1 << WGM21);
	TCCR2B = (1 << CS22);
	OCR2A = 249;
	TIMSK2 = (1 << OCIE2A);
}

static uint32_t millis(void)
{
	uint32_t m;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { m = ms_ticks; }
	return m;
}

/* ============================================================
   ACTUATORS
   ============================================================ */
static void Lift_Set(bool on)
{
#if INVERT_LIFT_FAN
	on = !on;
#endif
	if (on) PORTD |=  (1 << LIFT_FAN_PIN);
	else    PORTD &= ~(1 << LIFT_FAN_PIN);
}

static void Thrust_Set(uint8_t pwm)
{
	if (pwm == 0U) {
		TCCR0A &= ~(1 << COM0A1);
		PORTD &= ~(1 << THRUST_FAN_PIN);
	} else {
		OCR0A = pwm;
		TCCR0A |= (1 << COM0A1);
	}
}

static void Servo_Set(float deg, float limit)
{
	if (deg >  limit) deg =  limit;
	if (deg < -limit) deg = -limit;
	servo_cmd_deg = deg;
	float a = (float)SERVO_DIR * deg + SERVO_TRIM_DEG;
	if (a >  90.0f) a =  90.0f;
	if (a < -90.0f) a = -90.0f;
	OCR1A = (uint16_t)(((float)SERVO_CENTER_US + a * (float)SERVO_US_PER_DEG) * 2.0f);
}

static void Actuators_Init(void)
{
	DDRD |= (1 << LIFT_FAN_PIN) | (1 << THRUST_FAN_PIN);
	Lift_Set(false);
	PORTD &= ~(1 << THRUST_FAN_PIN);
	TCCR0A = (1 << WGM01) | (1 << WGM00);           // fast PWM, /64
	TCCR0B = (1 << CS01) | (1 << CS00);

	DDRB |= (1 << SERVO_PIN);
	ICR1 = 39999;                                   // 50 Hz, 0.5 us
	TCCR1A = (1 << COM1A1) | (1 << WGM11);
	TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);
	Servo_Set(0.0f, 90.0f);
}

/* ============================================================
   IR
   ============================================================ */
static void ADC_Init(void)
{
	DDRC &= ~(1 << IR_ADC_CHANNEL);
	DIDR0 = (1 << IR_ADC_CHANNEL);
	ADMUX = (1 << REFS0) | IR_ADC_CHANNEL;
	ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
}

static uint16_t ADC_Read(void)
{
	ADCSRA |= (1 << ADSC);
	while (ADCSRA & (1 << ADSC)) {}
	return ADC;
}

static float IR_RawToCm(uint16_t raw)
{
	float v = (float)raw * (ADC_VREF / 1023.0f);
	if (v < 0.35f) return IR_NONE_CM;
	float d = IR_FIT_A * powf(v, IR_FIT_B);
	if (d < IR_MIN_CM) d = IR_MIN_CM;
	if (d > IR_MAX_CM) d = IR_NONE_CM;
	return d;
}

static void IR_Update(void)
{
	uint16_t sum = 0;
	for (uint8_t i = 0; i < 4; i++) sum += ADC_Read();
	ir_buf[ir_idx] = IR_RawToCm((uint16_t)(sum / 4U));
	ir_idx = (uint8_t)((ir_idx + 1U) % IR_MEDIAN_N);

	float s[IR_MEDIAN_N];
	for (uint8_t i = 0; i < IR_MEDIAN_N; i++) s[i] = ir_buf[i];
	for (uint8_t i = 1; i < IR_MEDIAN_N; i++) {
		float k = s[i];
		int8_t j = (int8_t)i - 1;
		while (j >= 0 && s[j] > k) { s[j + 1] = s[j]; j--; }
		s[j + 1] = k;
	}
	ir_cm = s[IR_MEDIAN_N / 2];
}

// Distance along ref_heading + closing speed (derivative of the distance).
static void Forward_Update(void)
{
	float beam = (imu.yaw_deg - ref_heading) + (float)IR_BEAM_SIGN * servo_cmd_deg;
	fwd_ok = fabsf(beam) <= IR_VALID_MAX_BEAM_DEG && ir_cm < IR_NONE_CM;
	if (!fwd_ok) {
		fwd_cm = IR_NONE_CM;
		d_count = 0;            // speed history no longer continuous
		return;
	}
	fwd_cm = ir_cm * cosf(beam * 0.0174533f);

	for (uint8_t i = SPEED_WINDOW; i > 0; i--) d_hist[i] = d_hist[i - 1];
	d_hist[0] = fwd_cm;
	if (d_count < SPEED_WINDOW + 1) d_count++;
	if (d_count > SPEED_WINDOW) {
		float v = (d_hist[SPEED_WINDOW] - d_hist[0]) / ((float)SPEED_WINDOW * DT_S);
		close_cms += SPEED_EMA * (v - close_cms);
	}
}

/* ============================================================
   TWI + MPU-6050
   ============================================================ */
static bool TWI_Wait(void)
{
	uint16_t g = TWI_TIMEOUT;
	while (!(TWCR & (1 << TWINT))) if (--g == 0) return false;
	return true;
}
static void TWI_Stop(void) { TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWSTO); }
static bool TWI_Start(uint8_t a)
{
	TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
	if (!TWI_Wait()) return false;
	TWDR = a;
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
static bool MPU_Read(int16_t acc[3], int16_t *gz)
{
	uint8_t b[14];
	if (!TWI_Start(MPU_ADDR << 1) || !TWI_Write(0x3B) || !TWI_Start((MPU_ADDR << 1) | 1)) {
		TWI_Stop();
		return false;
	}
	for (uint8_t i = 0; i < 14; i++)
		if (!TWI_Read(&b[i], i < 13)) { TWI_Stop(); return false; }
	TWI_Stop();
	acc[0] = (int16_t)((b[0] << 8) | b[1]);
	acc[1] = (int16_t)((b[2] << 8) | b[3]);
	acc[2] = (int16_t)((b[4] << 8) | b[5]);
	*gz    = (int16_t)((b[12] << 8) | b[13]);
	return true;
}

static void MPU_Init(void)
{
	TWSR = 0; TWBR = 72; TWCR = (1 << TWEN);        // 100 kHz
	_delay_ms(100);
	mpu_ok = MPU_Write(0x6B, 0x01) && MPU_Write(0x1A, 0x03) &&
	         MPU_Write(0x1B, 0x08) && MPU_Write(0x1C, 0x00) &&
	         MPU_Write(0x19, 0x09);
}

static void MPU_Calibrate(void)
{
	int16_t a[3], gz;
	float sg = 0, sl = 0, sf = 0;
	uint16_t n = 0;
	for (uint16_t i = 0; i < CAL_SAMPLES; i++) {
		if (MPU_Read(a, &gz)) { sg += gz; sl += a[ACC_LAT_AXIS]; sf += a[ACC_FWD_AXIS]; n++; }
		_delay_ms(5);
	}
	if (n == 0) { mpu_ok = false; return; }
	gyro_bias_z = sg / n; acc_bias_lat = sl / n; acc_bias_fwd = sf / n;
}

static void IMU_Update(void)
{
	int16_t a[3], gz;
	if (!mpu_ok || !MPU_Read(a, &gz)) return;
	imu.rate_dps = (float)GYRO_Z_SIGN * ((float)gz - gyro_bias_z) / GYRO_LSB_PER_DPS;
	imu.yaw_deg += imu.rate_dps * DT_S;
	imu.a_lat_g = (float)ACC_LAT_SIGN * ((float)a[ACC_LAT_AXIS] - acc_bias_lat) / ACC_LSB_PER_G;
	imu.a_fwd_g = (float)ACC_FWD_SIGN * ((float)a[ACC_FWD_AXIS] - acc_bias_fwd) / ACC_LSB_PER_G;
	float al = (fabsf(imu.a_lat_g) < LAT_DEADBAND_G) ? 0.0f : imu.a_lat_g;
	imu.v_lat_mps += (al * GRAVITY - imu.v_lat_mps / LAT_LEAK_TAU_S) * DT_S;
}

/* ============================================================
   CONTROL HELPERS
   ============================================================ */
static float Heading_Control(float target, bool use_lat, bool learn)
{
	if (use_lat) {
		float off = -K_LAT_DEG_PER_MPS * imu.v_lat_mps;   // aim into the drift
		if (off >  LAT_MAX_DEG) off =  LAT_MAX_DEG;
		if (off < -LAT_MAX_DEG) off = -LAT_MAX_DEG;
		target += off;
	}
	float err = target - imu.yaw_deg;
	if (learn && fabsf(err) < I_ZONE_DEG) {
		yaw_integral += KI_YAW * err * DT_S;
		if (yaw_integral >  I_MAX_DEG) yaw_integral =  I_MAX_DEG;
		if (yaw_integral < -I_MAX_DEG) yaw_integral = -I_MAX_DEG;
	}
	return KP_YAW * err - KD_YAW * imu.rate_dps + yaw_integral;
}

// Distance (cm) the craft still travels if the brake is applied now.
static float Brake_DistanceCm(void)
{
	if (close_cms <= 0.0f) return 0.0f;
	float v = close_cms * 0.01f;                    // m/s
	return (v * BRAKE_LAG_S + v * v / (2.0f * brake_a)) * 100.0f;
}

static void Telemetry(void)
{
	char buf[100];
	snprintf(buf, sizeof(buf), "%s yaw=%d srv=%d ir=%d fwd=%d v=%d dstop=%d aB=%d\r\n",
	         phase, (int)(imu.yaw_deg * 10.0f), (int)servo_cmd_deg, (int)ir_cm,
	         (int)fwd_cm, (int)close_cms, (int)Brake_DistanceCm(), (int)(brake_a * 100.0f));
	UART_Puts(buf);
}

// One 10 ms control period: sensors are always updated (yaw keeps integrating
// even while waiting).
static void Tick(void)
{
	while ((int32_t)(millis() - t_next) < 0) {}
	t_next += LOOP_MS;
	if ((int32_t)(millis() - t_next) > (int32_t)(5U * LOOP_MS)) t_next = millis();
	IMU_Update();
	IR_Update();
	Forward_Update();
	if ((uint32_t)(millis() - t_tel) >= TELEMETRY_MS) { t_tel = millis(); Telemetry(); }
}

static void Wait_ms(uint32_t ms)
{
	uint32_t t0 = millis();
	while ((uint32_t)(millis() - t0) < ms) Tick();
}

static void Brake_Load(void)
{
	float a = BRAKE_A_DEFAULT;
	if (eeprom_read_byte(EE_ADDR_MAGIC) == EE_MAGIC) a = eeprom_read_float(EE_ADDR_BRAKE);
	if (!(a >= BRAKE_A_MIN && a <= BRAKE_A_MAX)) a = BRAKE_A_DEFAULT;   // also rejects NaN
	brake_a = a;
}

static void Brake_Save(void)
{
	eeprom_update_float(EE_ADDR_BRAKE, brake_a);
	eeprom_update_byte(EE_ADDR_MAGIC, EE_MAGIC);
}

/* ============================================================
   BEHAVIOURS
   ============================================================ */
// Lift on and wait for the skirt to inflate. First time only: re-zero the
// accelerometer while hovering (the tilt on the cushion differs from the floor).
static void Spool(bool rezero)
{
	phase = "SPOOL";
	Thrust_Set(0);
	Servo_Set(0.0f, 90.0f);
	Lift_Set(true);
	Wait_ms(LIFT_SPOOL_MS - HOVER_ZERO_MS);
	float sl = 0, sf = 0;
	uint16_t n = 0;
	uint32_t t0 = millis();
	while ((uint32_t)(millis() - t0) < HOVER_ZERO_MS) {
		Tick();
		sl += imu.a_lat_g; sf += imu.a_fwd_g; n++;
	}
	if (rezero && n > 0) {
		acc_bias_lat += (float)ACC_LAT_SIGN * (sl / n) * ACC_LSB_PER_G;
		acc_bias_fwd += (float)ACC_FWD_SIGN * (sf / n) * ACC_LSB_PER_G;
	}
	imu.v_lat_mps = 0.0f;
}

// Thrust off, lift off (skirt drags on the floor), wait until the craft is
// still, then learn the braking deceleration from what actually happened.
static void Brake(float v_cut_cms, float d_cut_cm, bool cut_ok)
{
	phase = "BRAKE";
	Thrust_Set(0);
	Servo_Set(0.0f, 90.0f);
	Lift_Set(false);

	uint32_t still_since = millis();
	while (1) {
		Tick();
		bool still = fabsf(imu.rate_dps) < STOPPED_RATE_DPS &&
		             (!fwd_ok || fabsf(close_cms) < STOPPED_SPEED_CMS);
		if (!still) still_since = millis();
		else if ((uint32_t)(millis() - still_since) >= STOPPED_HOLD_MS) break;
	}

	// Learn: travel after the cut s = v*lag + v^2/(2a)  ->  a = v^2 / (2 (s - v*lag))
	if (cut_ok && fwd_ok && v_cut_cms > 10.0f) {
		float v = v_cut_cms * 0.01f;
		float s = (d_cut_cm - fwd_cm) * 0.01f - v * BRAKE_LAG_S;
		if (s < 0.005f) s = 0.005f;
		float a_meas = v * v / (2.0f * s);
		if (a_meas < BRAKE_A_MIN) a_meas = BRAKE_A_MIN;
		if (a_meas > BRAKE_A_MAX) a_meas = BRAKE_A_MAX;
		brake_a = 0.5f * brake_a + 0.5f * a_meas;
		Brake_Save();
	}
	char buf[80];
	snprintf(buf, sizeof(buf), "Stopped: IR ahead=%d cm, a_brake=%d cm/s2\r\n",
	         fwd_ok ? (int)fwd_cm : -1, (int)(brake_a * 100.0f));
	UART_Puts(buf);
}

// Drive along `heading` and stop with the IR reading `stop_ir_cm`.
static uint8_t DriveAndStop(float heading, float stop_ir_cm, uint8_t cruise_pwm)
{
	phase = "CRUISE";
	ref_heading = heading;
	d_count = 0;
	close_cms = 0.0f;
	uint32_t t0 = millis();
	uint32_t t_prog = t0;
	float best_d = IR_NONE_CM + 1.0f;

	while (1) {
		Tick();
		bool lat = (uint32_t)(millis() - t0) > LAT_SETTLE_MS;
		Servo_Set(Heading_Control(heading, lat, true), SERVO_CRUISE_MAX_DEG);

		if (fwd_ok) {
			phase = "APPROACH";
			Thrust_Set(cruise_pwm < THRUST_APPROACH_PWM ? cruise_pwm : THRUST_APPROACH_PWM);
			float gap = fwd_cm - stop_ir_cm;
			if (Brake_DistanceCm() >= gap) { Brake(close_cms, fwd_cm, true); return DRIVE_STOPPED; }

			// Progress = getting closer to what the IR sees.
			if (fwd_cm < best_d - PROGRESS_CM) {
				best_d = fwd_cm;
				t_prog = millis();
			} else if ((uint32_t)(millis() - t_prog) >= STUCK_DRIVE_MS) {
				UART_Puts("Stuck driving\r\n");
				Thrust_Set(0);
				return DRIVE_STUCK;
			}
		} else {
			// Nothing measurable ahead: progress cannot be judged.
			best_d = IR_NONE_CM + 1.0f;
			t_prog = millis();
			Thrust_Set(cruise_pwm);
		}
		// Backup: wall hit while the IR could not see it.
		if (imu.a_fwd_g < -IMPACT_G && !(fwd_ok && fwd_cm > stop_ir_cm + 20.0f)) {
			UART_Puts("Impact\r\n");
			Brake(0.0f, 0.0f, false);
			return DRIVE_STOPPED;
		}
	}
}

// Point the IR at beam_deg (+ = left of the nose) and return the distance
// from the servo axis along the beam, or IR_NONE_CM if nothing is seen.
// The servo is left where it is.
static float ScanBeam(float beam_deg, uint32_t settle_ms)
{
	Servo_Set(beam_deg * (float)IR_BEAM_SIGN, 90.0f);
	Wait_ms(settle_ms);

	float s[SCAN_SAMPLES];
	for (uint8_t i = 0; i < SCAN_SAMPLES; i++) { Wait_ms(20); s[i] = ir_cm; }
	for (uint8_t i = 1; i < SCAN_SAMPLES; i++) {
		float k = s[i];
		int8_t j = (int8_t)i - 1;
		while (j >= 0 && s[j] > k) { s[j + 1] = s[j]; j--; }
		s[j + 1] = k;
	}
	float d = s[SCAN_SAMPLES / 2];
	if (d >= IR_NONE_CM) return IR_NONE_CM;
	return d + IR_FACE_FROM_AXIS_CM;
}

// Point the IR sideways (beam + = left), return the distance from the servo
// axis to the wall, perpendicular to the craft, or IR_NONE_CM if nothing seen.
static float ScanSide(float beam_deg)
{
	phase = "SCAN";
	float d = ScanBeam(beam_deg, SCAN_SETTLE_MS);
	Servo_Set(0.0f, 90.0f);
	if (d >= IR_NONE_CM) return IR_NONE_CM;
	return d * sinf(fabsf(beam_deg) * 0.0174533f);
}

static float WrapDeg(float a)
{
	while (a >  180.0f) a -= 360.0f;
	while (a < -180.0f) a += 360.0f;
	return a;
}

// Rotate in place to `target` (deg). Ends when the gyro says the craft points
// at the target and has stopped rotating. Lift is switched on first.
// Returns false if the craft got stuck (no angle progress).
static bool TurnInPlace(float target)
{
	Spool(false);
	phase = "TURN";
	float best = fabsf(target - imu.yaw_deg);
	uint32_t t_prog = millis();
	bool ok = true;
	while (1) {
		Tick();
		Servo_Set(Heading_Control(target, false, false), SERVO_MAX_DEG);
		Thrust_Set(THRUST_TURN_PWM);
		float e = fabsf(target - imu.yaw_deg);
		if (e < TURN_DONE_DEG && fabsf(imu.rate_dps) < TURN_DONE_RATE_DPS) break;

		if (e < best - PROGRESS_DEG) {
			best = e;
			t_prog = millis();
		} else if (e < 2.0f * TURN_DONE_DEG) {
			t_prog = millis();              // settling on the target, not stuck
		} else if ((uint32_t)(millis() - t_prog) >= STUCK_TURN_MS) {
			UART_Puts("Stuck turning\r\n");
			ok = false;
			break;
		}
	}
	Thrust_Set(0);
	Servo_Set(0.0f, 90.0f);
	return ok;
}

// Stuck: stop, sweep the IR across the front and go toward the opening that
// is closest to the wanted heading. Nothing open: rotate 90 deg and look
// again. Repeats until the craft has moved into an opening.
static void FindOpening(float want)
{
	float escape = 90.0f;
	char buf[80];

	while (1) {
		Brake(0.0f, 0.0f, false);           // lift off: still and stable
		phase = "SEARCH";

		bool found = false;
		float best_beam = 0.0f, best_d = 0.0f, best_cost = 0.0f;
		uint32_t settle = SCAN_SETTLE_MS;   // first step may be a long move
		for (float b = -SWEEP_MAX_DEG; b <= SWEEP_MAX_DEG + 0.1f; b += SWEEP_STEP_DEG) {
			float d = ScanBeam(b, settle);
			settle = SWEEP_SETTLE_MS;
			if (d < OPEN_MIN_CM) continue;          // wall too close: not an opening
			float cost = fabsf(WrapDeg(imu.yaw_deg + b - want));
			if (!found || cost < best_cost - 1.0f ||
			    (fabsf(cost - best_cost) <= 1.0f && d > best_d)) {
				found = true;
				best_beam = b;
				best_d = d;
				best_cost = cost;
			}
		}
		Servo_Set(0.0f, 90.0f);

		if (!found) {
			UART_Puts("No opening: rotating to look further\r\n");
			if (!TurnInPlace(imu.yaw_deg + escape)) escape = -escape;   // blocked: other way
			continue;
		}

		float dir = imu.yaw_deg + best_beam;
		snprintf(buf, sizeof(buf), "Opening at %d deg, %d cm\r\n",
		         (int)best_beam, best_d < IR_NONE_CM ? (int)best_d : -1);
		UART_Puts(buf);

		if (!TurnInPlace(dir)) continue;            // could not face it: search again

		// Move a little into the opening.
		if (best_d < IR_NONE_CM) {
			float stop_ir = best_d - IR_FACE_FROM_AXIS_CM - NUDGE_CM;
			if (stop_ir < IR_BEHIND_BOW_CM + STOP_MARGIN_CM) stop_ir = IR_BEHIND_BOW_CM + STOP_MARGIN_CM;
			if (DriveAndStop(dir, stop_ir, THRUST_CROSS_PWM) == DRIVE_STUCK) continue;
		} else {
			// Open beyond the IR range: short push straight ahead.
			phase = "NUDGE";
			uint32_t t0 = millis();
			while ((uint32_t)(millis() - t0) < NUDGE_PULSE_MS) {
				Tick();
				Servo_Set(Heading_Control(dir, false, false), SERVO_CRUISE_MAX_DEG);
				Thrust_Set(THRUST_CROSS_PWM);
			}
			Brake(0.0f, 0.0f, false);
		}
		return;
	}
}

// Turn to `target`, searching for an opening every time the turn gets stuck.
static void TurnTo(float target)
{
	while (!TurnInPlace(target)) FindOpening(target);
}

// Drive along `heading` and stop at `stop_ir_cm`, recovering when stuck.
static void DriveTo(float heading, float stop_ir_cm, uint8_t pwm)
{
	while (DriveAndStop(heading, stop_ir_cm, pwm) == DRIVE_STUCK) {
		FindOpening(heading);
		TurnTo(heading);                    // face the lane direction again
	}
}

/* ============================================================
   MAIN
   ============================================================ */
int main(void)
{
	cli();
	UART_Init();
	Timer2_Init();
	Actuators_Init();
	ADC_Init();
	sei();

	for (uint8_t i = 0; i < IR_MEDIAN_N; i++) ir_buf[i] = IR_NONE_CM;
	Brake_Load();
	UART_Puts("\r\nU-TURN TEST\r\n");
	_delay_ms(START_DELAY_MS);

	MPU_Init();
	UART_Puts("Calibrating IMU, keep still...\r\n");
	MPU_Calibrate();
	if (!mpu_ok) { UART_Puts("MPU-6050 NOT FOUND\r\n"); while (1) {} }
	imu.yaw_deg = 0.0f;
	t_next = millis();

	char buf[96];
	const float wall_stop_ir = IR_BEHIND_BOW_CM + STOP_MARGIN_CM;

	// 1. Lane width, measured on the floor before starting.
	float wl = ScanSide(+SCAN_BEAM_DEG);
	float wr = ScanSide(-SCAN_BEAM_DEG);
	float lane_w = (wl < IR_NONE_CM && wr < IR_NONE_CM) ? (wl + wr) : LANE_W_FALLBACK_CM;
	snprintf(buf, sizeof(buf), "Lane: left=%d right=%d width=%d cm\r\n",
	         (int)wl, (int)wr, (int)lane_w);
	UART_Puts(buf);

	// 2. Drive and stop before the end wall.
	float heading = 0.0f;
	Spool(true);
	DriveTo(heading, wall_stop_ir, THRUST_CRUISE_PWM);

	// 3. Which side is open? (nothing seen counts as open)
	float el = ScanSide(+SCAN_BEAM_DEG);
	float er = ScanSide(-SCAN_BEAM_DEG);
	bool left = el >= er;
	snprintf(buf, sizeof(buf), "End: left=%d right=%d -> turn %s\r\n",
	         (int)el, (int)er, left ? "LEFT" : "RIGHT");
	UART_Puts(buf);
	float step = left ? 90.0f : -90.0f;

	// 4. First 90 deg.
	heading += step;
	TurnTo(heading);

	// 5. Cross: stop when the craft centre is on the next lane centre, i.e.
	//    far wall at lane_w/2 from the centre, seen from the IR at the back.
	float cross_stop_ir = lane_w * 0.5f + AXIS_BEHIND_CENTER_CM - IR_FACE_FROM_AXIS_CM;
	snprintf(buf, sizeof(buf), "Cross: stop at IR=%d cm\r\n", (int)cross_stop_ir);
	UART_Puts(buf);
	DriveTo(heading, cross_stop_ir, THRUST_CROSS_PWM);

	// 6. Second 90 deg, then the new lane.
	heading += step;
	TurnTo(heading);
	UART_Puts("U-turn done\r\n");
#if CRUISE_AFTER_TURN
	DriveTo(heading, wall_stop_ir, THRUST_CRUISE_PWM);
#endif

	phase = "DONE";
	Thrust_Set(0);
	Lift_Set(false);
	while (1) Tick();
}
