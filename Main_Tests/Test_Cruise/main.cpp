/*
 * ENGR290 - Team 11 - CRUISE TEST (ultrasonic)
 *
 * Drives straight down one lane and stops with the US sensor reading
 * US_STOP_CM in front.
 *   - Heading held with the gyro (same steering as Full_Test: the IMU keeps
 *     the fan + US sensor pointing along the heading; the hull is corrected
 *     when it gets more than HULL_MAX_DEG off). No lateral correction.
 *   - Far from the wall (beyond US_APPROACH_CM): full thrust.
 *   - Inside US_APPROACH_CM: the speed follows a braking profile
 *         v_ref = sqrt(2 * A_APPROACH * (distance - US_STOP_CM))
 *     too slow  -> more thrust (it always keeps moving: v_ref >= V_MIN)
 *     too fast  -> less thrust, down to thrust off
 *     much too fast -> thrust off AND lift off (the skirt drags) until the
 *                      speed is back on the profile, then lift on again.
 *   - Final stop: thrust off + lift off as soon as the predicted braking
 *     distance reaches the gap left to US_STOP_CM (or the distance is
 *     already <= US_STOP_CM). The braking deceleration is LEARNED after each
 *     stop and saved in EEPROM.
 *
 * Wiring (same as Full_Test): lift PD4 (on/off), thrust PD6/OC0A (PWM),
 * servo PB1/OC1A, HC-SR04 TRIG PB5 / ECHO PD3 (INT1) mounted on the thrust
 * fan (turns with the servo), MPU-6050 on SDA/SCL. Serial 9600 baud.
 *
 * Use: place the craft at the start of a lane pointing down the lane, reset,
 * keep it still for ~3 s (IMU calibration), then let it go.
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
   STOP / APPROACH (distances seen BY THE SENSOR, cm)
   ============================================================ */
#define US_STOP_CM              25.0f   // wanted distance once stopped
#define US_APPROACH_CM          100.0f  // speed regulation starts here
#define A_APPROACH_MPS2         0.5f    // deceleration planned by the profile
                                        // (must be well below the real brake)
#define V_MIN_MPS               0.10f   // profile never asks for less: the
                                        // craft keeps creeping to US_STOP_CM
#define BRAKE_PULSE_HI          1.3f    // v > HI * v_ref (+0.05): lift off too
#define BRAKE_PULSE_LO          1.0f    // v < LO * v_ref: lift back on

/* ============================================================
   PINS / SIGNS (same as Full_Test/main.cpp)
   ============================================================ */
#define LIFT_FAN_PIN            PD4
#define THRUST_FAN_PIN          PD6     // OC0A
#define SERVO_PIN               PB1     // OC1A
#define US_TRIG_PIN             PB5     // HC-SR04 TRIG
                                        // HC-SR04 ECHO on PD3 (INT1)
#define INVERT_LIFT_FAN         0

#define GYRO_Z_SIGN             1       // + yaw = nose LEFT
#define SERVO_DIR               (-1)
// Sensor on the fan. The fan is at the FRONT (pulling): a turn-left command
// points the fan, and the sensor, to the left -> +1. (Rear pusher: -1.)
#define US_BEAM_SIGN            (1)
#define ACC_FWD_AXIS            0
#define ACC_FWD_SIGN            1

/* ============================================================
   FANS / SERVO
   ============================================================ */
#define THRUST_CRUISE_PWM       255U
#define THRUST_APPROACH_START   120U    // thrust when entering the approach,
                                        // then regulated
#define K_PWM_PER_MPS           100.0f  // PWM change per US reading per m/s of
                                        // speed error (v_ref - v)

#define SERVO_CENTER_US         1500
#define SERVO_US_PER_DEG        10
#define SERVO_TRIM_DEG          0.0f
#define SERVO_CRUISE_MAX_DEG    35.0f

/* ============================================================
   HEADING CONTROL
   CRUISE_HOLD_SENSOR 1: the IMU keeps the FAN + SENSOR along the heading
     (servo = -hull error); the hull is corrected with the PID when it is
     more than HULL_MAX_DEG off, until back within HULL_OK_DEG.
   CRUISE_HOLD_SENSOR 0: PID keeps the HULL on the heading.
   ============================================================ */
#define CRUISE_HOLD_SENSOR      1
#define HULL_MAX_DEG            30.0f
#define HULL_OK_DEG             10.0f

#define KP_YAW                  2.0f
#define KD_YAW                  0.40f
#define KI_YAW                  0.60f
#define I_MAX_DEG               15.0f
#define I_ZONE_DEG              10.0f

/* ============================================================
   BRAKING MODEL  d_stop = v * BRAKE_LAG_S + v^2 / (2 * a_brake)
   a_brake is learned; the value below is only the first guess.
   ============================================================ */
#define BRAKE_A_DEFAULT         1.5f    // m/s^2
#define BRAKE_A_MIN             0.2f
#define BRAKE_A_MAX             8.0f
#define BRAKE_LAG_S             0.15f   // US delay + skirt collapse after lift off
#define STOPPED_SPEED_MPS       0.03f
#define STOPPED_RATE_DPS        5.0f
#define STOPPED_HOLD_MS         400U
#define BRAKE_MAX_MS            3000U
#define EE_ADDR_MAGIC           ((uint8_t *)0)
#define EE_ADDR_BRAKE           ((float *)1)
#define EE_MAGIC                0xB8    // new value: IR-era data is not reused

#define IMPACT_G                0.60f   // backup if the US misses the wall

/* ============================================================
   US SENSOR (HC-SR04)   d[cm] = echo[us] / 58
   ============================================================ */
#define US_PERIOD_MS            60U
#define US_US_PER_CM            58.0f
#define US_MIN_CM               2.0f
#define US_MAX_CM               300.0f
#define US_NONE_CM              999.0f      // nothing in range
#define US_MEDIAN_N             3
#define US_ECHO_TIMEOUT_US      30000UL     // longer echo = module timeout = miss
#define US_MISS_MAX             4           // misses in a row before "nothing"
#define US_STUCK_HIGH_MS        250U
#define US_VALID_MAX_BEAM_DEG   15.0f       // ignore when the beam is off axis
#define V_EMA                   0.5f        // speed filter (per reading)
#define V_MAX_MPS               3.0f        // reject absurd speed estimates

/* ============================================================
   IMU / TIMING / UART
   ============================================================ */
#define MPU_ADDR                0x68
#define ACC_LSB_PER_G           16384.0f
#define GYRO_LSB_PER_DPS        65.5f
#define CAL_SAMPLES             300U
#define TWI_TIMEOUT             20000U

#define LOOP_MS                 10U
#define DT_S                    0.010f
#define START_DELAY_MS          2000U
#define LIFT_SPOOL_MS           1500U
#define HOVER_ZERO_MS           600U
#define TELEMETRY_MS            200U

#define UART_BAUD               9600UL
#define UBRR_VALUE              (((F_CPU + 4UL * UART_BAUD) / (8UL * UART_BAUD)) - 1UL)
#define TX_BUF_SIZE             256U        // uint8_t indices wrap by themselves

/* ============================================================
   GLOBALS
   ============================================================ */
typedef struct {
	float yaw_deg, rate_dps, a_fwd_g;
} imu_t;

static volatile uint32_t ms_ticks = 0;
static bool mpu_ok = false;
static float gyro_bias_z = 0.0f, acc_bias_fwd = 0.0f;
static imu_t imu;

// US
static volatile uint32_t t1_ovf = 0;            // Timer1 overflows (20 ms each)
static volatile uint32_t echo_rise_ticks = 0;
static volatile uint32_t echo_width_ticks = 0;  // 0.5 us ticks
static volatile bool echo_rise_seen = false;
static volatile bool echo_new = false;
static float us_buf[US_MEDIAN_N];
static uint8_t us_idx = 0;
static float us_cm = US_NONE_CM;                // median filtered
static float us_dt_s = 0.06f;                   // time between the last two values
static bool us_new = false;                     // new value this tick

static float servo_cmd_deg = 0.0f;  // + = turn left
static float yaw_integral = 0.0f;
static bool hull_fix = false;

static float ref_heading = 0.0f;    // axis the distance is projected on
static float fwd_cm = US_NONE_CM;   // distance along ref_heading
static bool fwd_ok = false;         // beam on axis AND something in range
static float prev_fwd = US_NONE_CM;
static float v_mps = 0.0f;          // closing speed toward the wall

static float brake_a = BRAKE_A_DEFAULT;
static uint32_t t_next = 0, t_tel = 0;
static const char *phase = "BOOT";
static float v_ref_mps = 0.0f;      // telemetry
static uint8_t thrust_pwm = 0;      // telemetry
static bool lift_on = false;        // telemetry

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
	lift_on = on;
#if INVERT_LIFT_FAN
	on = !on;
#endif
	if (on) PORTD |=  (1 << LIFT_FAN_PIN);
	else    PORTD &= ~(1 << LIFT_FAN_PIN);
}

static void Thrust_Set(uint8_t pwm)
{
	thrust_pwm = pwm;
	if (pwm == 0U) {
		TCCR0A &= ~(1 << COM0A1);       // fast PWM at 0 still spikes: disconnect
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

ISR(TIMER1_OVF_vect) { t1_ovf++; }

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
	TIMSK1 |= (1 << TOIE1);                         // overflow count for the US echo
	Servo_Set(0.0f, 90.0f);
}

/* ============================================================
   HC-SR04 (same driver as Full_Test)
   Echo edges time-stamped with Timer1 (0.5 us, TOP 39999) + its overflow
   count, pending overflow handled as in the Assignment 1 USS code.
   ============================================================ */
#define T1_PERIOD_TICKS         40000UL

static uint32_t T1_Ticks_ISR(void)
{
	uint16_t tcnt = TCNT1;
	uint32_t ovf = t1_ovf;
	if ((TIFR1 & (1 << TOV1)) && tcnt < (T1_PERIOD_TICKS / 2UL)) ovf++;
	return ovf * T1_PERIOD_TICKS + tcnt;
}

ISR(INT1_vect)
{
	uint32_t t = T1_Ticks_ISR();
	if (PIND & (1 << PD3)) {
		echo_rise_ticks = t;
		echo_rise_seen = true;
	} else if (echo_rise_seen) {
		echo_width_ticks = t - echo_rise_ticks;
		echo_rise_seen = false;
		echo_new = true;
	}
}

static void US_Init(void)
{
	DDRB |= (1 << US_TRIG_PIN);
	PORTB &= ~(1 << US_TRIG_PIN);
	DDRD &= ~(1 << PD3);
	PORTD &= ~(1 << PD3);
	EICRA = (EICRA & ~((1 << ISC11) | (1 << ISC10))) | (1 << ISC10);   // any edge
	EIFR = (1 << INTF1);
	EIMSK |= (1 << INT1);
	for (uint8_t i = 0; i < US_MEDIAN_N; i++) us_buf[i] = US_NONE_CM;
}

static void US_Trigger(void)
{
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { echo_rise_seen = false; echo_new = false; }
	PORTB |= (1 << US_TRIG_PIN);
	_delay_us(12);
	PORTB &= ~(1 << US_TRIG_PIN);
}

static float Median3(const float *v)
{
	float a = v[0], b = v[1], c = v[2];
	if (a > b) { float t = a; a = b; b = t; }
	if (b > c) b = c;
	return (a > b) ? a : b;
}

static void US_Push(float d, uint32_t now)
{
	static uint32_t t_last = 0;
	us_dt_s = (float)(now - t_last) * 0.001f;
	t_last = now;
	us_buf[us_idx] = d;
	us_idx = (uint8_t)((us_idx + 1U) % US_MEDIAN_N);
	us_cm = Median3(us_buf);
}

// Every 10 ms. Collects the previous ping every US_PERIOD_MS and sends a new
// one once ECHO is low. A missed echo keeps the last distance (up to
// US_MISS_MAX misses). Returns true when a new value entered the filter.
static bool US_Update(uint32_t now)
{
	static uint32_t t_trig = 0;
	static bool started = false, collected = false;
	static uint8_t misses = 0;
	bool fresh = false;

	if (started && !collected && (uint32_t)(now - t_trig) >= US_PERIOD_MS) {
		collected = true;
		bool got;
		uint32_t w;
		ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
			got = echo_new;
			w = echo_width_ticks;
			echo_new = false;
		}
		uint32_t w_us = w / 2UL;
		if (got && w_us < US_ECHO_TIMEOUT_US) {
			float d = (float)w_us / US_US_PER_CM;
			if (d < US_MIN_CM) d = US_MIN_CM;
			if (d > US_MAX_CM) d = US_NONE_CM;
			misses = 0;
			US_Push(d, now);
			fresh = true;
		} else {
			if (misses < 255U) misses++;
			if (misses >= US_MISS_MAX) { US_Push(US_NONE_CM, now); fresh = true; }
		}
	}
	if (!started || collected) {
		bool echo_high = (PIND & (1 << PD3)) != 0;
		if (!echo_high || (uint32_t)(now - t_trig) >= US_STUCK_HIGH_MS) {
			US_Trigger();
			t_trig = now;
			started = true;
			collected = false;
		}
	}
	return fresh;
}

// a - b wrapped to -180..+180 deg (yaw is continuous).
static float AngleDiff(float a, float b)
{
	float d = fmodf(a - b, 360.0f);
	if (d >  180.0f) d -= 360.0f;
	if (d < -180.0f) d += 360.0f;
	return d;
}

// Distance along ref_heading + closing speed, on each new US value.
static void Forward_Update(void)
{
	float beam = (imu.yaw_deg - ref_heading) + (float)US_BEAM_SIGN * servo_cmd_deg;
	bool on_axis = fabsf(beam) <= US_VALID_MAX_BEAM_DEG;
	fwd_ok = on_axis && us_cm < US_NONE_CM;
	fwd_cm = fwd_ok ? us_cm * cosf(beam * 0.0174533f) : US_NONE_CM;
	if (!us_new) return;

	if (fwd_ok && prev_fwd < US_NONE_CM) {
		float dt = (us_dt_s > 0.02f) ? us_dt_s : 0.02f;
		float v = (prev_fwd - fwd_cm) * 0.01f / dt;
		if (fabsf(v) <= V_MAX_MPS) v_mps += V_EMA * (v - v_mps);
	}
	prev_fwd = fwd_ok ? fwd_cm : US_NONE_CM;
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
	float sg = 0, sf = 0;
	uint16_t n = 0;
	for (uint16_t i = 0; i < CAL_SAMPLES; i++) {
		if (MPU_Read(a, &gz)) { sg += gz; sf += a[ACC_FWD_AXIS]; n++; }
		_delay_ms(5);
	}
	if (n == 0) { mpu_ok = false; return; }
	gyro_bias_z = sg / n; acc_bias_fwd = sf / n;
}

static void IMU_Update(void)
{
	int16_t a[3], gz;
	if (!mpu_ok || !MPU_Read(a, &gz)) return;
	imu.rate_dps = (float)GYRO_Z_SIGN * ((float)gz - gyro_bias_z) / GYRO_LSB_PER_DPS;
	imu.yaw_deg += imu.rate_dps * DT_S;
	imu.a_fwd_g = (float)ACC_FWD_SIGN * ((float)a[ACC_FWD_AXIS] - acc_bias_fwd) / ACC_LSB_PER_G;
}

/* ============================================================
   CONTROL HELPERS
   ============================================================ */
// PID on the hull heading (servo deg, + = turn left).
static float Heading_Control(float target, bool learn)
{
	float err = target - imu.yaw_deg;
	if (learn && fabsf(err) < I_ZONE_DEG) {
		yaw_integral += KI_YAW * err * DT_S;
		if (yaw_integral >  I_MAX_DEG) yaw_integral =  I_MAX_DEG;
		if (yaw_integral < -I_MAX_DEG) yaw_integral = -I_MAX_DEG;
	}
	return KP_YAW * err - KD_YAW * imu.rate_dps + yaw_integral;
}

// Keeps the craft going straight along `heading` (servo command, deg).
static float Steer(float heading)
{
#if CRUISE_HOLD_SENSOR
	float hull_err = AngleDiff(heading, imu.yaw_deg);
	if (!hull_fix && fabsf(hull_err) > HULL_MAX_DEG) hull_fix = true;
	if ( hull_fix && fabsf(hull_err) < HULL_OK_DEG)  hull_fix = false;
	if (hull_fix) return Heading_Control(heading, false);      // bring the hull back
	return (float)US_BEAM_SIGN * hull_err;                     // fan + sensor on heading
#else
	return Heading_Control(heading, true);
#endif
}

// Distance (cm) the craft still travels if the full brake is applied now.
static float Brake_DistanceCm(void)
{
	if (v_mps <= 0.0f) return 0.0f;
	return (v_mps * BRAKE_LAG_S + v_mps * v_mps / (2.0f * brake_a)) * 100.0f;
}

static void Telemetry(void)
{
	char buf[112];
	snprintf(buf, sizeof(buf),
	         "%s yaw=%d srv=%d us=%d fwd=%d v=%d vref=%d pwm=%u lift=%u dstop=%d aB=%d\r\n",
	         phase, (int)(imu.yaw_deg * 10.0f), (int)servo_cmd_deg, (int)us_cm,
	         fwd_ok ? (int)fwd_cm : -1, (int)(v_mps * 100.0f), (int)(v_ref_mps * 100.0f),
	         (unsigned)thrust_pwm, (unsigned)lift_on, (int)Brake_DistanceCm(),
	         (int)(brake_a * 100.0f));
	UART_Puts(buf);
}

// One 10 ms control period: sensors are always updated (yaw keeps
// integrating even while waiting).
static void Tick(void)
{
	while ((int32_t)(millis() - t_next) < 0) {}
	t_next += LOOP_MS;
	if ((int32_t)(millis() - t_next) > (int32_t)(5U * LOOP_MS)) t_next = millis();
	IMU_Update();
	us_new = US_Update(millis());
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
// Lift on and wait for the skirt to inflate. Re-zero the forward
// accelerometer while hovering (the tilt on the cushion differs).
static void Spool(void)
{
	phase = "SPOOL";
	Thrust_Set(0);
	Servo_Set(0.0f, 90.0f);
	Lift_Set(true);
	Wait_ms(LIFT_SPOOL_MS - HOVER_ZERO_MS);
	float sf = 0;
	uint16_t n = 0;
	uint32_t t0 = millis();
	while ((uint32_t)(millis() - t0) < HOVER_ZERO_MS) {
		Tick();
		sf += imu.a_fwd_g; n++;
	}
	if (n > 0) acc_bias_fwd += (float)ACC_FWD_SIGN * (sf / n) * ACC_LSB_PER_G;
}

// Thrust off, lift off (skirt drags on the floor), keep the sensor on the
// heading, wait until the craft is still, then learn the real braking
// deceleration (only when the cut happened with the lift on).
static void Brake(float heading, float v_cut, float d_cut, bool learn)
{
	phase = "BRAKE";
	Thrust_Set(0);
	Lift_Set(false);

	uint32_t t0 = millis(), still_since = millis();
	while ((uint32_t)(millis() - t0) < BRAKE_MAX_MS) {
		Tick();
		Servo_Set(Steer(heading), SERVO_CRUISE_MAX_DEG);
		bool still = fabsf(imu.rate_dps) < STOPPED_RATE_DPS &&
		             (!fwd_ok || fabsf(v_mps) < STOPPED_SPEED_MPS);
		if (!still) still_since = millis();
		else if ((uint32_t)(millis() - still_since) >= STOPPED_HOLD_MS) break;
	}

	// Travel after the cut: s = v*lag + v^2/(2a)  ->  a = v^2 / (2 (s - v*lag))
	if (learn && fwd_ok && v_cut > 0.10f) {
		float s = (d_cut - fwd_cm) * 0.01f - v_cut * BRAKE_LAG_S;
		if (s < 0.005f) s = 0.005f;
		float a_meas = v_cut * v_cut / (2.0f * s);
		if (a_meas < BRAKE_A_MIN) a_meas = BRAKE_A_MIN;
		if (a_meas > BRAKE_A_MAX) a_meas = BRAKE_A_MAX;
		brake_a = 0.5f * brake_a + 0.5f * a_meas;
		Brake_Save();
	}
	Servo_Set(0.0f, 90.0f);
	char buf[80];
	snprintf(buf, sizeof(buf), "Stopped: us=%d cm (target %d), a_brake=%d cm/s2\r\n",
	         fwd_ok ? (int)fwd_cm : -1, (int)US_STOP_CM, (int)(brake_a * 100.0f));
	UART_Puts(buf);
}

// Drive along `heading`, regulate the speed in the approach zone and stop
// with the US reading US_STOP_CM.
static void DriveAndStop(float heading)
{
	phase = "CRUISE";
	ref_heading = heading;
	prev_fwd = US_NONE_CM;
	v_mps = 0.0f;
	hull_fix = false;
	float pwm = (float)THRUST_APPROACH_START;
	bool approach = false;
	bool pulse = false;             // lift-off brake pulse in progress

	while (1) {
		Tick();
		Servo_Set(Steer(heading), SERVO_CRUISE_MAX_DEG);

		// Entering the approach zone (stays in it: no going back to full).
		if (!approach && fwd_ok && fwd_cm <= US_APPROACH_CM) {
			approach = true;
			pwm = (float)THRUST_APPROACH_START;
		}

		if (!approach) {
			phase = "CRUISE";
			v_ref_mps = 0.0f;
			Thrust_Set(THRUST_CRUISE_PWM);
		} else {
			float gap_cm = fwd_ok ? fwd_cm - US_STOP_CM : 0.0f;
			float v = (v_mps > 0.0f) ? v_mps : 0.0f;

			// Final stop: the full brake now ends right at US_STOP_CM.
			if (fwd_ok && (gap_cm <= 0.0f || Brake_DistanceCm() >= gap_cm)) {
				Brake(heading, v, fwd_cm, !pulse);
				return;
			}

			// Speed profile toward US_STOP_CM.
			float g = (gap_cm > 0.0f) ? gap_cm * 0.01f : 0.0f;
			v_ref_mps = sqrtf(2.0f * A_APPROACH_MPS2 * g);
			if (v_ref_mps < V_MIN_MPS) v_ref_mps = V_MIN_MPS;

			if (us_new && fwd_ok) {
				// Thrust: integral-like correction on the speed error.
				pwm += K_PWM_PER_MPS * (v_ref_mps - v);
				if (pwm < 0.0f) pwm = 0.0f;
				if (pwm > (float)THRUST_CRUISE_PWM) pwm = (float)THRUST_CRUISE_PWM;

				// Much too fast: thrust off is not enough on a cushion of
				// air, drag the skirt (lift off) until back on the profile.
				if (!pulse && v > BRAKE_PULSE_HI * v_ref_mps + 0.05f) {
					pulse = true;
					pwm = 0.0f;
				} else if (pulse && v < BRAKE_PULSE_LO * v_ref_mps) {
					pulse = false;
				}
			}

			phase = pulse ? "APPR-BRAKE" : "APPROACH";
			Lift_Set(!pulse);
			Thrust_Set(pulse ? 0U : (uint8_t)pwm);
		}

		// Backup: wall hit while the US could not see it.
		if (imu.a_fwd_g < -IMPACT_G && !(fwd_ok && fwd_cm > US_STOP_CM + 20.0f)) {
			UART_Puts("Impact\r\n");
			Brake(heading, 0.0f, 0.0f, false);
			return;
		}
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
	US_Init();
	sei();

	Brake_Load();
	UART_Puts("\r\nCRUISE TEST (US)\r\n");
	_delay_ms(START_DELAY_MS);

	MPU_Init();
	UART_Puts("Calibrating IMU, keep still...\r\n");
	MPU_Calibrate();
	if (!mpu_ok) { UART_Puts("MPU-6050 NOT FOUND\r\n"); while (1) {} }
	imu.yaw_deg = 0.0f;
	t_next = millis();

	Spool();
	DriveAndStop(0.0f);

	phase = "DONE";
	Thrust_Set(0);
	Lift_Set(false);
	Servo_Set(0.0f, 90.0f);
	while (1) Tick();
}
