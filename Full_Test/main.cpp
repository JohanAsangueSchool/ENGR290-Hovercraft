/*
 * ENGR290 - Team 11 - Autonomous hovercraft (Design 3)
 *
 * Hardware
 *   Hull     : rounded rectangle, bag skirt
 *   Lift fan : Delta AFB1212SH          -> PD4 (MOSFET, on/off only)
 *   Thrust   : Sunon MEC0251V1-000U-A99 -> PD6 / OC0A (MOSFET, hardware PWM)
 *              mounted on the steering servo (vectored thrust)
 *   Servo    : HS-311                   -> PB1 / OC1A (P9)
 *   US       : HC-SR04 ultrasonic       -> TRIG PB5, ECHO PD3 (INT1)
 *              mounted where the IR was (side of the thrust fan, ROTATES WITH
 *              THE SERVO; servo centred = looking straight ahead).
 *              If it is fixed to the hull instead, set US_ON_SERVO to 0.
 *   IMU      : MPU-6050                 -> SDA PC4 / SCL PC5 (P7)
 *   Battery  : LiPo 350 mAh packs
 *
 * Run: explore (no fixed track pattern)
 *   1. Fans off, craft still: calibrate gyro + accelerometer bias.
 *   2. Lift on, wait for the skirt to inflate.
 *   3. CRUISE: drive forward, holding the heading with the gyro (PID on yaw)
 *      and cancelling side drift with the accelerometer.
 *   4. Distance straight ahead (US, fan centred) > US_STOP_CM: keep going.
 *      <= US_APPROACH_CM: approach brake (thrust off + LIFT OFF, the skirt
 *      drags) to kill the cruise speed. Once still: if still > US_STOP_CM,
 *      re-lift and CREEP forward (no approach brake), thrust adjusted to
 *      hold CREEP_SPEED_MPS (a fixed low PWM may not move the craft).
 *      <= US_STOP_CM: BRAKE (thrust off + lift off), then scan.
 *      (Extra stop reasons, off by default: STOP_PREDICT_SLIDE,
 *      IMPACT_DETECT_ENABLE, STUCK_DETECT_ENABLE.)
 *   5. SCAN 180 deg: craft resting on the floor, the servo sweeps the fan
 *      (and the US sensor on it) from -90 to +90 deg in SCAN_STEP_DEG steps.
 *      Choose the direction with the highest clear distance, even if none
 *      is above US_STOP_CM.
 *      Dead-loop avoidance: a heading that led nowhere (stopped again
 *      within ADVANCE_OK_MS) is remembered and avoided by the next scans;
 *      after ESCAPE_AFTER blocked scans in a row, turn around 180 deg.
 *   6. RELIFT, ROTATE in place to the chosen direction, back to 3.
 *   The run ends after RUN_MAX_MS (0 = never).
 *
 * Timer usage
 *   Timer0 : fast PWM on OC0A (thrust fan)
 *   Timer1 : 50 Hz servo PWM on OC1A
 *   Timer2 : 1 ms time base, also 4 us timestamps for the US echo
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
   1 = bench test: fans OFF, servo performs heading hold, US + IMU
       printed. Use it to check every sign below before running.
   ============================================================ */
#define APP_MODE                0

/* ============================================================
   PINS
   ============================================================ */
#define LIFT_FAN_PIN            PD4
#define THRUST_FAN_PIN          PD6     // OC0A
#define SERVO_PIN               PB1     // OC1A
#define US_TRIG_PIN             PB5     // HC-SR04 TRIG (P10)
// HC-SR04 ECHO:
//   0 = PB0 (P10), pin change interrupt PCINT0
//   1 = PD3, external interrupt INT1 (pin used by the Assignment 1 USS code)
#define US_ECHO_ON_PD3          1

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
#define SERVO_DIR               -1

// Accelerometer axis pointing to the LEFT of the craft:
// 0 = ax, 1 = ay, 2 = az ; sign +1 / -1.
// Lift the LEFT side of the craft (tilt it to the right): printed alat must
// become POSITIVE (the accelerometer measures the upward reaction to gravity).
#define ACC_LAT_AXIS            1
#define ACC_LAT_SIGN            1
// Axis pointing FORWARD (wall-impact detection). Lift the NOSE: printed afwd
// must become POSITIVE.
#define ACC_FWD_AXIS            0
#define ACC_FWD_SIGN            1

// 0: HIGH on PD4 turns the lift fan on. 1: LOW turns it on.
#define INVERT_LIFT_FAN         0

/* ============================================================
   FAN POWER
   Lift fan: on/off only (full battery voltage when on).
   Thrust fan: PWM. The fans are 12 V parts (13.8 V max). With 2 x 2S in
   series (4S, up to 16.8 V) the thrust duty is limited:
   200/255 * 16.8 V = 13.2 V. With a 3S pack (12.6 V max) it can be 255.
   ============================================================ */
#define THRUST_CRUISE_PWM       255U    // straight lanes
#define THRUST_CREEP_PWM        120U    // creeping from US_APPROACH_CM to US_STOP_CM:
                                        // START value, then adjusted to hold:
#define CREEP_SPEED_MPS         0.15f   // wanted creep speed (US closing speed)
#define CREEP_PWM_STEP          8.0f    // PWM change per US reading (~every 60 ms)
#define CREEP_PWM_MIN           60U
#define THRUST_TURN_PWM         255U    // turning in place (fan at 90 deg)
#define THRUST_MAX_PWM          255U

/* ============================================================
   SERVO (HS-311: 600..2400 us = 0..180 deg, 10 us / deg)
   ============================================================ */
#define SERVO_CENTER_US         1500
#define SERVO_US_PER_DEG        10
#define SERVO_TRIM_DEG          0.0f    // adjust so the fan pushes straight
#define SERVO_MAX_DEG           85.0f   // mechanical limit used while turning
#define SERVO_CRUISE_MAX_DEG    35.0f   // limit while driving straight

/* ============================================================
   CRUISE STEERING
   The US sensor turns with the fan. If the servo steers the HULL, the beam
   swings and sees the side walls -> false stops / scans.
   1: the IMU keeps the FAN + SENSOR pointing along the heading
      (servo = -hull error). The hull is only corrected (PID) when it is
      more than HULL_MAX_DEG off, until it is back within HULL_OK_DEG.
   0: the IMU keeps the HULL on the heading (PID), beam swings with it.
   ============================================================ */
#define CRUISE_HOLD_SENSOR      1
#define HULL_MAX_DEG            30.0f
#define HULL_OK_DEG             10.0f

/* ============================================================
   HEADING CONTROL (servo deflection in deg)
   ============================================================ */
#define KP_YAW                  2.0f    // deg servo / deg heading error
#define KD_YAW                  0.40f   // deg servo / (deg/s) yaw rate
#define KI_YAW                  0.60f   // deg servo / (deg*s) (lift fan torque)
#define I_MAX_DEG               15.0f   // integral clamp (servo deg)
#define I_ZONE_DEG              10.0f   // integrate only when |error| below

// Side-drift cancellation: aim the thrust slightly into the drift.
// The side speed is measured along the LANE (held heading), not the hull,
// so a hull that is yawed off the heading does not fake a drift.
// CRUISE_HOLD_SENSOR 1: the fan (+ US beam) is offset from the heading.
// CRUISE_HOLD_SENSOR 0: the hull set point is offset.
// This damps the drift SPEED; it cannot bring the craft back to its line
// (no sensor measures the side position).
// Check in APP_MODE 1: slide the craft LEFT on the bench (no rotation):
// vlat must go positive and the fan must turn so it would pull RIGHT.
#define LAT_CORR_ENABLE         1
#define K_LAT_DEG_PER_MPS       40.0f   // heading offset per m/s of side speed
#define LAT_MAX_DEG             8.0f
#define LAT_LEAK_TAU_S          1.5f    // leaky integrator (kills accel drift)
#define LAT_DEADBAND_G          0.03f
#define LAT_SETTLE_MS           600U    // ignore after a turn

/* ============================================================
   SCAN 180 deg (find the direction with the highest clear distance)
   Angles are SERVO angles; the US beam then points at
   US_BEAM_SIGN * angle relative to the nose.
   ============================================================ */
#define SCAN_HALF_DEG           90      // sweep -90 .. +90 (integer, deg)
#define SCAN_STEP_DEG           15      // step (integer, must divide SCAN_HALF_DEG)
#define SCAN_POSITIONS          (2 * SCAN_HALF_DEG / SCAN_STEP_DEG + 1)
#if (SCAN_HALF_DEG % SCAN_STEP_DEG) != 0
#error "SCAN_STEP_DEG must divide SCAN_HALF_DEG"
#endif
// 0: each direction scored by its own reading.
// n: a direction is only as clear as the lowest of itself and n neighbours
//    on each side (the hull is wider than the US beam: a ray can slip past
//    an obstacle corner the hull would hit).
#define SCAN_CORRIDOR           0
#define SCAN_FIRST_SETTLE_MS    450U    // servo travel from centre to -90
#define SCAN_SETTLE_MS          150U    // servo travel between two angles
#define SCAN_READINGS           3       // US readings per angle (median)
#define SCAN_POS_TIMEOUT_MS     700U    // give up on missing readings
#define SCAN_TIE_CM             2.0f    // closer than this = tie: smaller turn wins
#define SCAN_STUCK_EXCLUDE_DEG  25      // after stuck/impact: ignore |angle| below

/* ============================================================
   DEAD-LOOP AVOIDANCE
   ============================================================ */
#define ADVANCE_OK_MS           1500U   // leg (from the turn to the next scan,
                                        // creeping included) shorter than this
                                        // = that heading led nowhere
#define FAIL_MEMORY             4       // dead-end headings remembered
#define FAIL_TOL_DEG            20.0f   // scan avoids directions this close to one
#define ESCAPE_AFTER            3       // blocked scans in a row (best clear
                                        // <= US_STOP_CM) -> turn around 180 deg

/* ============================================================
   ROTATE (in place, to the chosen direction)
   ============================================================ */
#define TURN_DONE_DEG           12.0f   // turn finished when |error| below
#define TURN_TIMEOUT_MS         8000U   // last resort: give up and move on
#define TURN_MIN_SERVO_DEG      40.0f   // min fan angle while turning, so the
                                        // craft does not stall just short of
                                        // the target (low P output near the end)
// Stall detection while turning: if the heading moved less than
// STUCK_MIN_DEG during STUCK_CHECK_MS, the craft is stuck (static friction,
// skirt catching...). Push: fan back to TURN_PUSH_DEG, SAME turn direction,
// for UNSTICK_MS. The craft starts sliding (sliding friction is lower than
// static friction) and the turn torque can then take over.
#define STUCK_CHECK_MS          800U
#define STUCK_MIN_DEG           3.0f
#define UNSTICK_MS              500U
#define TURN_PUSH_DEG           45.0f

/* ============================================================
   CRUISE: stuck detection, run length
   ============================================================ */
// Stop + scan ONLY when the distance ahead is <= US_STOP_CM; otherwise keep
// going straight on the IMU heading. The extra stop reasons below are off.
#define STOP_PREDICT_SLIDE      0       // 1: stop earlier by the predicted slide
#define STUCK_DETECT_ENABLE     0       // 1: also stop when no progress ahead
#define ADVANCE_MIN_MS          800U    // after a rotate: no stuck/impact check
#define PROG_WINDOW_MS         1500U   // stuck if, over this window, the US
#define PROG_MIN_CM             5.0f    // distance ahead shrank less than this
#define RUN_MAX_MS              0UL     // stop everything after this (0 = never)

/* ============================================================
   US THRESHOLDS (distance seen BY THE SENSOR, in cm)
   The sensor sits beside the thrust fan at the back, so these include
   the distance between the sensor and the bow. Tune on the track.
   HC-SR04: valid ~2..400 cm, 15 deg cone.
   ============================================================ */
#define US_APPROACH_CM          100.0f  // cut lift + thrust here (approach brake),
                                        // then creep to US_STOP_CM
#define US_STOP_CM              25.0f   // wanted gap (seen by the sensor) once
                                        // STOPPED. Increase to stop farther.
#define US_CONFIRM_COUNT        1       // consecutive NEW readings required
                                        // (one reading every US_PERIOD_MS; the
                                        // median of 3 already removes spikes)

// Predicted slide after the brake: d = v * BRAKE_LAG_S + v^2 / (2 * BRAKE_A)
// v = closing speed measured with the US. The brake starts when
// distance - d < US_STOP_CM. If it still stops too close, LOWER BRAKE_A
// (or raise BRAKE_LAG_S); if it stops too far, raise BRAKE_A.
#define BRAKE_A_MPS2            1.5f    // deceleration with lift off (m/s^2)
#define BRAKE_LAG_S             0.20f   // US delay (ping + median) + skirt collapse
#define V_CLOSE_MAX_MPS         3.0f    // reject absurd speed estimates
#define US_VALID_MAX_BEAM_DEG   15.0f   // ignore the US when the beam points more
                                        // than this away from the lane axis
                                        // (it would hit a side wall)
// 1: sensor turns with the fan (on the servo). 0: fixed to the hull.
// The scan needs the sensor on the servo.
#define US_ON_SERVO             1
#if !US_ON_SERVO
#error "SCAN sweeps the US with the servo: the sensor must be on the fan"
#endif
// Sensor on the fan. Rear pusher fan: to turn LEFT the fan face turns
// RIGHT, so the beam looks right: -1. Fan at the front pulling: +1.
// This craft: the fan is at the FRONT (it moves toward the fan side) -> +1.
// Check: APP_MODE 1, servo deflected so the craft would turn LEFT (srv > 0):
// the sensor must look to the LEFT of the nose.
#define US_BEAM_SIGN            (1)

// Wall impact backup (IMU): forward deceleration spike.
#define IMPACT_DETECT_ENABLE    0       // 1: also stop on an impact
#define IMPACT_G                0.60f
#define IMPACT_COUNT            2       // consecutive samples

/* ============================================================
   TIMING
   ============================================================ */
#define LOOP_MS                 10U
#define DT_S                    0.010f
#define START_DELAY_MS          2000U   // after reset, before calibration
#define LIFT_SPOOL_MS           1500U
#define HOVER_ZERO_MS           600U    // last part of spool: re-zero accel
#define LIFT_RESPOOL_MS         1500U   // skirt re-inflation after a brake

/* ============================================================
   BRAKE: thrust off + lift off, skirt drags on the floor
   ============================================================ */
#define BRAKE_MIN_MS            400U    // always brake at least this long
#define BRAKE_MAX_MS            2500U   // then go on even if not detected still
#define STOPPED_RATE_DPS        5.0f
#define STOPPED_ACC_G           0.08f   // |a_fwd| below: no more sliding friction
#define STOPPED_HOLD_MS         250U
#define TELEMETRY_MS            100U

/* ============================================================
   IMU
   ============================================================ */
#define MPU_ADDR                0x68
#define ACC_LSB_PER_G           16384.0f    // +-2 g
#define GYRO_LSB_PER_DPS        65.5f       // +-500 deg/s
#define GYRO_DEADBAND_DPS       0.0f        // >0 hides slow rotation -> heading drift
#define CAL_SAMPLES             300U
#define TWI_TIMEOUT             20000U
#define GRAVITY                 9.80665f

/* ============================================================
   US SENSOR (HC-SR04)
   d[cm] = echo[us] / 58
   ============================================================ */
#define US_PERIOD_MS            60U         // trigger period (datasheet: >= 60 ms,
                                            // lets the previous echo die out)
#define US_US_PER_CM            58.0f
#define US_MIN_CM               2.0f
#define US_MAX_CM               300.0f      // beyond: treated as nothing seen
#define US_NONE_CM              999.0f      // nothing in range / no echo
#define US_MEDIAN_N             3           // median of the last 3 readings
#define US_ECHO_TIMEOUT_US      30000UL     // echo longer than this = module timeout
                                            // (no echo came back): a MISS
#define US_MISS_MAX             4           // misses in a row before reporting
                                            // "nothing" (999); before that the
                                            // last good distance is kept
#define US_STUCK_HIGH_MS        250U        // ECHO high this long: trigger anyway

/* ============================================================
   UART
   ============================================================ */
#define UART_BAUD               9600UL     // U2X: 0.8 % error at 16 MHz
#define UBRR_VALUE              (((F_CPU + 4UL * UART_BAUD) / (8UL * UART_BAUD)) - 1UL)  // rounded
#define TX_BUF_SIZE             256U        // 256: uint8_t indices wrap by themselves

/* ============================================================
   TYPES & GLOBALS
   ============================================================ */
typedef enum {
	ST_SPOOL = 0,
	ST_CRUISE,
	ST_BRAKE,
	ST_SCAN,
	ST_RELIFT,
	ST_ROTATE,
	ST_DONE
} state_t;

typedef struct {
	float yaw_deg;      // continuous (not wrapped), + = left
	float rate_dps;     // + = turning left
	float a_lat_g;      // + = accelerating to the left
	float a_fwd_g;
	float v_lat_mps;    // leaky estimate, + = drifting left of the LANE axis
} imu_t;

static volatile uint32_t ms_ticks = 0;

static bool mpu_ok = false;
static float gyro_bias_z = 0.0f;
static float acc_bias_lat = 0.0f;
static float acc_bias_fwd = 0.0f;
static imu_t imu;

static float us_buf[US_MEDIAN_N];
static uint8_t us_idx = 0;
static float us_cm = US_NONE_CM;            // median filtered distance

static volatile uint32_t t1_ovf = 0;        // Timer1 overflows (one per 20 ms)
static volatile uint32_t echo_rise_ticks = 0;
static volatile uint32_t echo_width_ticks = 0;  // 0.5 us ticks
static volatile bool echo_rise_seen = false;
static volatile bool echo_new = false;
static volatile uint8_t echo_edges = 0;     // diagnostic: edges seen on ECHO
static float us_raw_cm = US_NONE_CM;        // last unfiltered reading (telemetry),
                                            // -1 = miss (no echo)
static float us_dt_s = 0.06f;               // time between the last two readings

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
   TIMER2: 1 ms time base
   CTC, prescaler 64, OCR2A = 249 -> 16 MHz / 64 / 250 = 1 kHz.
   ============================================================ */
ISR(TIMER2_COMPA_vect)
{
	ms_ticks++;
}

static void Timer2_Init(void)
{
	TCCR2A = (1 << WGM21);                  // CTC, OC2x disconnected
	TCCR2B = (1 << CS22);                   // /64
	OCR2A = 249;
	TIMSK2 = (1 << OCIE2A);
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

/* ============================================================
   LIFT FAN: plain on/off on PD4 (no PWM)
   ============================================================ */
static void Lift_Set(bool on)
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
	TIMSK1 |= (1 << TOIE1);                         // overflow count for the US echo
}

ISR(TIMER1_OVF_vect)
{
	t1_ovf++;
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
   HC-SR04 ULTRASONIC
   TRIG PB5: 10 us pulse. ECHO: interrupt on both edges.
   Edges are time-stamped with Timer1 (servo timer, 0.5 us per tick, TOP
   39999 = one overflow every 20 ms) + its overflow count, as in the
   working Assignment 1 USS code. An echo can last up to ~38 ms, so it
   spans one or two overflows.
   ============================================================ */
#define T1_PERIOD_TICKS         40000UL     // ICR1 + 1

// Timer1 time in 0.5 us ticks. Call with interrupts disabled (ISR).
static uint32_t T1_Ticks_ISR(void)
{
	uint16_t tcnt = TCNT1;
	uint32_t ovf = t1_ovf;
	// Overflow happened just before this ISR: TOV1 is set but its ISR has
	// not run yet, and TCNT1 has already wrapped to a small value.
	if ((TIFR1 & (1 << TOV1)) && tcnt < (T1_PERIOD_TICKS / 2UL)) ovf++;
	return ovf * T1_PERIOD_TICKS + tcnt;
}

static void Echo_Edge_ISR(bool high)
{
	uint32_t t = T1_Ticks_ISR();
	echo_edges++;
	if (high) {
		echo_rise_ticks = t;
		echo_rise_seen = true;
	} else if (echo_rise_seen) {
		echo_width_ticks = t - echo_rise_ticks;
		echo_rise_seen = false;
		echo_new = true;
	}
}

#if US_ECHO_ON_PD3
ISR(INT1_vect)       { Echo_Edge_ISR((PIND & (1 << PD3)) != 0); }
#else
ISR(PCINT0_vect)     { Echo_Edge_ISR((PINB & (1 << PB0)) != 0); }
#endif

static void US_Init(void)
{
	DDRB |= (1 << US_TRIG_PIN);
	PORTB &= ~(1 << US_TRIG_PIN);
#if US_ECHO_ON_PD3
	DDRD &= ~(1 << PD3);
	PORTD &= ~(1 << PD3);
	EICRA = (EICRA & ~((1 << ISC11) | (1 << ISC10))) | (1 << ISC10);   // any edge
	EIFR = (1 << INTF1);
	EIMSK |= (1 << INT1);
#else
	DDRB &= ~(1 << PB0);
	PORTB &= ~(1 << PB0);                   // no pull-up, the module drives it
	PCMSK0 |= (1 << PCINT0);                // PB0
	PCIFR = (1 << PCIF0);
	PCICR |= (1 << PCIE0);
#endif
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
	if (a > b) { float t = a; a = b; b = t; }   // a <= b
	if (b > c) b = c;                            // b = min(max(a,b), c)
	return (a > b) ? a : b;
}

static bool US_EchoHigh(void)
{
#if US_ECHO_ON_PD3
	return (PIND & (1 << PD3)) != 0;
#else
	return (PINB & (1 << PB0)) != 0;
#endif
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

// Called every loop (10 ms). Every US_PERIOD_MS: collect the result of the
// previous ping, then send a new one (only once ECHO is low again: a ping
// sent while the module is still busy is ignored by it).
// A missed echo (none, or module timeout) does NOT become 999 at once: the
// last good distance is kept until US_MISS_MAX misses in a row.
// Returns true when a NEW value was added to the filter (us_cm updated).
static bool US_Update(uint32_t now)
{
	static uint32_t t_trig = 0;
	static bool started = false;
	static bool collected = false;          // result of the last ping read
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
		uint32_t w_us = w / 2UL;            // 0.5 us ticks -> us
		if (got && w_us < US_ECHO_TIMEOUT_US) {
			float d = (float)w_us / US_US_PER_CM;
			if (d < US_MIN_CM) d = US_MIN_CM;
			if (d > US_MAX_CM) d = US_NONE_CM;  // real echo, just far: valid
			us_raw_cm = d;
			misses = 0;
			US_Push(d, now);
			fresh = true;
		} else {
			us_raw_cm = -1.0f;
			if (misses < 255U) misses++;
			if (misses >= US_MISS_MAX) {    // really nothing there
				US_Push(US_NONE_CM, now);
				fresh = true;
			}
		}
	}

	if (!started || collected) {
		if (!US_EchoHigh() || (uint32_t)(now - t_trig) >= US_STUCK_HIGH_MS) {
			US_Trigger();
			t_trig = now;
			started = true;
			collected = false;
		}
	}
	return fresh;
}

// a - b wrapped to -180..+180 deg (yaw is continuous, not wrapped).
static float AngleDiff(float a, float b)
{
	float d = fmodf(a - b, 360.0f);
	if (d >  180.0f) d -= 360.0f;
	if (d < -180.0f) d += 360.0f;
	return d;
}

// Value added to the filter by the last US_Update() that returned true.
static float US_Last(void)
{
	return us_buf[(uint8_t)((us_idx + US_MEDIAN_N - 1U) % US_MEDIAN_N)];
}

// Beam direction relative to the reference heading (lane axis)
// = craft heading error (+ fan angle if the sensor is on the fan).
// Only trust it when the beam is close to the axis, and project the
// reading on that axis.
static bool US_ForwardCm(float ref_heading_deg, float *out)
{
	float beam = imu.yaw_deg - ref_heading_deg;
#if US_ON_SERVO
	beam += (float)US_BEAM_SIGN * servo_cmd_deg;
#endif
	if (fabsf(beam) > US_VALID_MAX_BEAM_DEG) return false;
	if (us_cm >= US_NONE_CM) { *out = US_NONE_CM; return true; }
	*out = us_cm * cosf(beam * 0.0174533f);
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

// lane_hdg_deg: heading of the lane axis (the heading being held); the side
// speed is estimated perpendicular to it.
static void IMU_Update(float lane_hdg_deg)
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

	// Rotate body accelerations into the lane frame. Hull yawed e to the left
	// of the lane: body forward has a lane-left component sin(e).
	float e = (imu.yaw_deg - lane_hdg_deg) * 0.0174533f;
	float al = imu.a_lat_g * cosf(e) + imu.a_fwd_g * sinf(e);
	if (fabsf(al) < LAT_DEADBAND_G) al = 0.0f;
	// Leaky integrator: v' = a - v/tau  (accelerometer drift cannot build up)
	imu.v_lat_mps += (al * GRAVITY - imu.v_lat_mps / LAT_LEAK_TAU_S) * DT_S;
}

/* ============================================================
   HEADING CONTROL
   ============================================================ */
// Heading offset (deg, + = left) that aims the thrust into the side drift.
// Drifting left (v > 0) -> aim slightly right (negative offset).
static float Lat_Offset_Deg(void)
{
#if LAT_CORR_ENABLE
	float off = -K_LAT_DEG_PER_MPS * imu.v_lat_mps;
	if (off >  LAT_MAX_DEG) off =  LAT_MAX_DEG;
	if (off < -LAT_MAX_DEG) off = -LAT_MAX_DEG;
	return off;
#else
	return 0.0f;
#endif
}

// Returns the servo command (deg, + = turn left).
static float Heading_Control(float target_deg, bool use_lat, bool integrate)
{
	float target = target_deg;
	if (use_lat) target += Lat_Offset_Deg();

	float err = target - imu.yaw_deg;

	// The lift fan torque is constant in the body frame, so the integral is
	// always applied (also while crossing) but only learned when driving
	// straight with a small error (anti wind-up).
	if (integrate && fabsf(err) < I_ZONE_DEG) {
		yaw_integral += KI_YAW * err * DT_S;
		if (yaw_integral >  I_MAX_DEG) yaw_integral =  I_MAX_DEG;
		if (yaw_integral < -I_MAX_DEG) yaw_integral = -I_MAX_DEG;
	}

	return KP_YAW * err - KD_YAW * imu.rate_dps + yaw_integral;
}

/* ============================================================
   TELEMETRY
   ============================================================ */
static const char *const STATE_NAME[] = {
	"SPOOL", "CRUISE", "BRAKE", "SCAN", "RELIFT", "ROTATE", "DONE"
};

static void Telemetry(state_t st, uint8_t n_scans, float target)
{
	char buf[112];
	// us = filtered / raw distance, e = echo edges seen (wraps at 256):
	// e frozen -> no signal on the ECHO pin (wiring / wrong pin).
	snprintf(buf, sizeof(buf),
	         "%s S%u yaw=%d tgt=%d r=%d srv=%d us=%d/%d e=%u vlat=%d alat=%d afwd=%d\r\n",
	         STATE_NAME[st], (unsigned)n_scans,
	         (int)(imu.yaw_deg * 10.0f), (int)(target * 10.0f),
	         (int)imu.rate_dps, (int)servo_cmd_deg, (int)us_cm, (int)us_raw_cm,
	         (unsigned)echo_edges,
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
	Lift_Init();
	Thrust_Init();
	Servo_Init();
	US_Init();
	TWI_Init();
	sei();

	Lift_Set(false);
	Thrust_Set(0);
	Servo_Set(0.0f, SERVO_MAX_DEG);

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
			IMU_Update(0.0f);
			(void)US_Update(now);
			Servo_Set(Heading_Control(0.0f, true, false), SERVO_MAX_DEG);
		}
		if ((uint32_t)(now - t_tel) >= 250U) {
			t_tel = now;
			Telemetry(ST_SPOOL, 0, 0.0f);
		}
	}
#else
	/* ---------------- COMPETITION RUN ---------------- */
	state_t st = ST_SPOOL;
	uint8_t n_scans = 0;
	float heading = 0.0f;           // heading held while cruising
	float target = 0.0f;            // current heading set point
	bool stop_stuck = false;        // last stop was stuck/impact (not obstacle)
	// dead-loop avoidance
	float failed_hdg[FAIL_MEMORY];  // headings that led nowhere
	uint8_t n_failed = 0, failed_next = 0;
	uint8_t blocked_count = 0;      // blocked scans in a row

	// cruise
	uint8_t confirm = 0;
	uint8_t impact = 0;
	uint8_t cruise_fresh = 0;       // fresh US readings since entering cruise
	bool creep = false;             // cruising slowly to US_STOP_CM (no approach brake)
	bool creep_next = false;        // next cruise starts in creep mode
	float creep_pwm = (float)THRUST_CREEP_PWM;  // adaptive creep thrust
	bool hull_fix = false;          // cruise: hull too far off, PID on the hull
	bool stop_approach = false;     // last brake was the approach brake
	uint32_t t_leg = 0;             // when this heading was started (after a scan)
	float v_close = 0.0f;           // closing speed on what is ahead (m/s)
	float prev_fwd = US_NONE_CM;
	uint32_t t_prog = 0;            // progress window start (0 = not started)
	float d_prog = 0.0f;
	(void)impact; (void)t_prog; (void)d_prog;   // unused when options are off
	(void)hull_fix;
	// spool
	float hover_sum_lat = 0.0f, hover_sum_fwd = 0.0f;
	uint16_t hover_n = 0;
	// brake
	uint32_t t_still = 0;
	// scan
	uint8_t scan_i = 0;
	uint32_t t_pos = 0;
	uint8_t n_samples = 0;
	float samples[SCAN_READINGS];
	float scan_d[SCAN_POSITIONS];   // free distance measured at each angle
	float scan_yaw = 0.0f;
	// rotate
	uint32_t t_stuck = 0;
	float yaw_stuck = 0.0f;
	uint32_t t_kick = 0;
	float kick_dir = 0.0f;
	char msg[64];

	Lift_Set(true);
	uint32_t t_state = millis();
	uint32_t t_run = t_state;
	uint32_t t_loop = t_state, t_tel = t_state;

	while (1) {
		uint32_t now = millis();
		if ((uint32_t)(now - t_loop) < LOOP_MS) continue;
		t_loop += LOOP_MS;
		if ((uint32_t)(now - t_loop) > 5U * LOOP_MS) t_loop = now;  // resync

		IMU_Update(heading);
		bool us_new = US_Update(now);

		if (RUN_MAX_MS != 0UL && st != ST_DONE && (uint32_t)(now - t_run) >= RUN_MAX_MS) {
			st = ST_DONE;
			UART_Puts("Run time over\r\n");
		}

		uint32_t in_state = now - t_state;
		float fwd_cm = US_NONE_CM;
		bool fwd_ok = US_ForwardCm(heading, &fwd_cm);
		float servo = 0.0f;
		float limit = SERVO_CRUISE_MAX_DEG;
		uint8_t thrust = 0;
		bool go_cruise = false;

		switch (st) {
		case ST_SPOOL:
			// Let the skirt inflate before pushing.
			// The craft sits at a different tilt on the cushion than on the
			// floor; a 2 deg tilt is 0.035 g of fake side acceleration, so the
			// accelerometer bias is measured again while hovering.
			if (in_state >= LIFT_SPOOL_MS - HOVER_ZERO_MS) {
				hover_sum_lat += imu.a_lat_g;
				hover_sum_fwd += imu.a_fwd_g;
				hover_n++;
			}
			if (in_state >= LIFT_SPOOL_MS) {
				if (hover_n > 0U) {
					acc_bias_lat += (float)ACC_LAT_SIGN * (hover_sum_lat / (float)hover_n) * ACC_LSB_PER_G;
					acc_bias_fwd += (float)ACC_FWD_SIGN * (hover_sum_fwd / (float)hover_n) * ACC_LSB_PER_G;
				}
				yaw_integral = 0.0f;
				heading = imu.yaw_deg;
				t_leg = now;
				go_cruise = true;
			}
			break;

		case ST_CRUISE: {
			target = heading;
#if CRUISE_HOLD_SENSOR
			{
				float hull_err = AngleDiff(heading, imu.yaw_deg);
				if (!hull_fix && fabsf(hull_err) > HULL_MAX_DEG) hull_fix = true;
				if ( hull_fix && fabsf(hull_err) < HULL_OK_DEG)  hull_fix = false;
				if (hull_fix) {
					servo = Heading_Control(target, false, false);   // bring the hull back
				} else {
					// Beam (and thrust) direction = yaw + US_BEAM_SIGN * servo
					// = heading + side-drift offset (<= LAT_MAX_DEG, well inside
					// US_VALID_MAX_BEAM_DEG; US_ForwardCm projects it with cos).
					float off = (in_state > LAT_SETTLE_MS) ? Lat_Offset_Deg() : 0.0f;
					servo = (float)US_BEAM_SIGN * (hull_err + off);
				}
			}
#else
			servo = Heading_Control(target, in_state > LAT_SETTLE_MS, true);
#endif

			// Fan just came back to the centre: wait until the US filter only
			// holds readings taken straight ahead before deciding to go.
			if (us_new && cruise_fresh < US_MEDIAN_N) cruise_fresh++;
			if (cruise_fresh < US_MEDIAN_N) {
				thrust = 0;
				break;
			}
			if (cruise_fresh == US_MEDIAN_N) {
				// First decision: already close (just turned, or stopped by
				// the approach brake): creep, no approach brake.
				cruise_fresh++;
				if (fwd_ok && fwd_cm <= US_APPROACH_CM) creep = true;
			}

			thrust = creep ? THRUST_CREEP_PWM : THRUST_CRUISE_PWM;

			// Closing speed from consecutive US readings (filtered).
			if (us_new) {
				bool valid = fwd_ok && fwd_cm < US_NONE_CM;
				if (valid && prev_fwd < US_NONE_CM) {
					float dt = (us_dt_s > 0.02f) ? us_dt_s : 0.02f;
					float v = (prev_fwd - fwd_cm) * 0.01f / dt;
					if (v < 0.0f) v = 0.0f;
					if (v <= V_CLOSE_MAX_MPS) v_close = 0.5f * v_close + 0.5f * v;
				}
				prev_fwd = valid ? fwd_cm : US_NONE_CM;

				// Creep: adjust the thrust to hold CREEP_SPEED_MPS. A fixed low
				// PWM may not move the craft at all (friction, battery level).
				if (creep && valid) {
					if (v_close < 0.7f * CREEP_SPEED_MPS)      creep_pwm += CREEP_PWM_STEP;
					else if (v_close > 1.3f * CREEP_SPEED_MPS) creep_pwm -= CREEP_PWM_STEP;
					if (creep_pwm < (float)CREEP_PWM_MIN)        creep_pwm = (float)CREEP_PWM_MIN;
					if (creep_pwm > (float)THRUST_CRUISE_PWM)    creep_pwm = (float)THRUST_CRUISE_PWM;
				}
			}
			if (creep) thrust = (uint8_t)creep_pwm;
			float d_slide_cm = (v_close * BRAKE_LAG_S +
			                    v_close * v_close / (2.0f * BRAKE_A_MPS2)) * 100.0f;

			bool stop = false, stuck = false;
			const char *why = "";

			// Obstacle / wall ahead: the ONLY reason to stop and scan
			// (unless STOP_PREDICT_SLIDE / IMPACT / STUCK are enabled).
#if STOP_PREDICT_SLIDE
			float d_stop = fwd_cm - d_slide_cm;
#else
			float d_stop = fwd_cm;
#endif
			bool approach = false;
			if (us_new && fwd_ok && d_stop <= US_STOP_CM) {
				if (++confirm >= US_CONFIRM_COUNT) { stop = true; why = "obstacle"; }
			} else if (us_new && fwd_ok) {
				confirm = 0;
			}
			// Approach brake: lift off from US_APPROACH_CM to kill the speed.
			if (!stop && !creep && us_new && fwd_ok && fwd_cm <= US_APPROACH_CM) {
				stop = true;
				approach = true;
				why = "approach";
			}

			if (in_state > ADVANCE_MIN_MS) {
#if IMPACT_DETECT_ENABLE
				// Obstacle strips also jolt the craft: only believe an impact
				// when the US does not clearly see open space ahead.
				bool us_clear = fwd_ok && fwd_cm >= US_APPROACH_CM;   // clear ahead
				if (imu.a_fwd_g < -IMPACT_G && !us_clear) {
					if (++impact >= IMPACT_COUNT) { stop = true; stuck = true; why = "impact"; }
				} else {
					impact = 0;
				}
#endif
#if STUCK_DETECT_ENABLE
				// Stuck: thrusting but the distance ahead does not shrink.
				// Only measurable when something is in US range.
				if (us_new) {
					bool v = fwd_ok && fwd_cm < US_MAX_CM;
					if (!v) {
						t_prog = 0;
					} else if (t_prog == 0) {
						t_prog = now; d_prog = fwd_cm;
					} else if ((uint32_t)(now - t_prog) >= PROG_WINDOW_MS) {
						if (d_prog - fwd_cm < PROG_MIN_CM) { stop = true; stuck = true; why = "stuck"; }
						t_prog = now; d_prog = fwd_cm;
					}
				}
#endif
			}

			if (stop) {
				stop_stuck = stuck;
				stop_approach = approach;
				if (approach) {
					// Not a scan stop: nothing to judge about this heading yet.
				} else if ((uint32_t)(now - t_leg) < ADVANCE_OK_MS) {
					// Got nowhere this way: remember it, the next scans avoid it.
					failed_hdg[failed_next] = heading;
					failed_next = (uint8_t)((failed_next + 1U) % FAIL_MEMORY);
					if (n_failed < FAIL_MEMORY) n_failed++;
				} else {
					// Real progress: old dead ends are behind us.
					n_failed = 0;
					blocked_count = 0;
				}
				Lift_Set(false);            // brake: the skirt drags on the floor
				t_still = 0;
				st = ST_BRAKE;
				t_state = now;
				snprintf(msg, sizeof(msg), "Stop (%s) us=%d v=%d slide=%d\r\n",
				         why, (int)fwd_cm, (int)(v_close * 100.0f), (int)d_slide_cm);
				UART_Puts(msg);
			}
			break;
		}

		case ST_BRAKE: {
			// Thrust off, lift off, fan straight. Wait until the craft is still.
			bool still = fabsf(imu.rate_dps) < STOPPED_RATE_DPS &&
			             fabsf(imu.a_fwd_g) < STOPPED_ACC_G;
			if (!still)            t_still = 0;
			else if (t_still == 0) t_still = now;
			bool stopped = in_state > BRAKE_MIN_MS && t_still != 0 &&
			               (uint32_t)(now - t_still) >= STOPPED_HOLD_MS;
			if (stopped || in_state > BRAKE_MAX_MS) {
				if (stop_approach && !(fwd_ok && fwd_cm <= US_STOP_CM)) {
					// Approach brake done, obstacle not reached yet: re-lift
					// and creep the rest of the way on the same heading.
					stop_approach = false;
					creep_next = true;
					target = heading;
					Lift_Set(true);
					st = ST_RELIFT;
					t_state = now;
					snprintf(msg, sizeof(msg), "Creep from us=%d\r\n", (int)fwd_cm);
					UART_Puts(msg);
				} else {
					stop_approach = false;
					scan_i = 0;
					n_samples = 0;
					scan_yaw = imu.yaw_deg;
					t_pos = now;
					st = ST_SCAN;
					t_state = now;
				}
			}
			break;
		}

		case ST_SCAN: {
			// Lift off, thrust off: the craft rests on the floor and does not
			// move while the fan + US sensor sweep.
			limit = (float)SCAN_HALF_DEG;
			float ang = (float)(-SCAN_HALF_DEG + (int16_t)scan_i * SCAN_STEP_DEG);
			servo = ang;
			target = scan_yaw + (float)US_BEAM_SIGN * ang;   // telemetry: where it looks
			uint32_t settle = (scan_i == 0U) ? SCAN_FIRST_SETTLE_MS : SCAN_SETTLE_MS;
			uint32_t t_in = now - t_pos;

			if (t_in >= settle && us_new && n_samples < SCAN_READINGS) {
				samples[n_samples++] = US_Last();
			}
			if (n_samples >= SCAN_READINGS || t_in >= settle + SCAN_POS_TIMEOUT_MS) {
				// Distance this way: median of 3, else the smallest (cautious),
				// none at all: unknown, counted as blocked.
				float d = 0.0f;
				if (n_samples >= 3U) {
					d = Median3(samples);
				} else if (n_samples > 0U) {
					d = samples[0];
					for (uint8_t k = 1; k < n_samples; k++) if (samples[k] < d) d = samples[k];
				}
				if (d >= US_NONE_CM) d = US_MAX_CM + 1.0f;   // nothing in range: wide open
				scan_d[scan_i] = d;
				snprintf(msg, sizeof(msg), "  scan srv=%d beam=%d d=%d\r\n",
				         (int)ang, (int)((float)US_BEAM_SIGN * ang), (int)d);
				UART_Puts(msg);

				scan_i++;
				n_samples = 0;
				t_pos = now;
				if (scan_i >= SCAN_POSITIONS) {
					n_scans++;
					// Choose the highest clear distance.
					// Pass 0: skip directions near a remembered dead end.
					// Pass 1 (only if pass 0 found nothing): allow them.
					float best_d = -1.0f, best_beam = 0.0f;
					float clr[SCAN_POSITIONS];      // -1 = not allowed
					for (uint8_t pass = 0; pass < 2U && best_d < 0.0f; pass++) {
						for (uint8_t i = 0; i < SCAN_POSITIONS; i++) {
							clr[i] = -1.0f;
							float a = (float)(-SCAN_HALF_DEG + (int16_t)i * SCAN_STEP_DEG);
							float beam = (float)US_BEAM_SIGN * a;       // + = left
							if (stop_stuck && fabsf(a) < (float)SCAN_STUCK_EXCLUDE_DEG) continue;
							if (pass == 0U) {
								bool avoid = false;
								for (uint8_t f = 0; f < n_failed; f++)
									if (fabsf(AngleDiff(scan_yaw + beam, failed_hdg[f])) < FAIL_TOL_DEG)
										avoid = true;
								if (avoid) continue;
							}
							float clear = scan_d[i];
							for (int8_t k = -SCAN_CORRIDOR; k <= SCAN_CORRIDOR; k++) {
								int16_t j = (int16_t)i + k;
								if (j < 0 || j >= (int16_t)SCAN_POSITIONS) continue;
								if (scan_d[j] < clear) clear = scan_d[j];
							}
							clr[i] = clear;
							if (clear > best_d) best_d = clear;
						}
					}
					// Among directions within SCAN_TIE_CM of the best, the
					// smallest turn wins.
					float best_turn = 1000.0f;
					for (uint8_t i = 0; i < SCAN_POSITIONS; i++) {
						if (clr[i] < 0.0f || clr[i] < best_d - SCAN_TIE_CM) continue;
						float beam = (float)US_BEAM_SIGN *
						             (float)(-SCAN_HALF_DEG + (int16_t)i * SCAN_STEP_DEG);
						if (fabsf(beam) < best_turn) {
							best_turn = fabsf(beam);
							best_beam = beam;
						}
					}
					if (best_d < 0.0f) best_d = 0.0f;

					bool blocked = best_d <= US_STOP_CM;
					if (blocked) blocked_count++;
					else         blocked_count = 0;

					if (blocked && blocked_count >= ESCAPE_AFTER) {
						// Same dead end again and again: look the other way.
						target = scan_yaw + 180.0f;
						blocked_count = 0;
						snprintf(msg, sizeof(msg), "Dead end (best %d cm): turn around\r\n",
						         (int)best_d);
					} else {
						target = scan_yaw + best_beam;
						snprintf(msg, sizeof(msg), "Go: turn %d deg (+ = left), clear %d cm%s\r\n",
						         (int)best_beam, (int)best_d, blocked ? " (blocked)" : "");
					}
					UART_Puts(msg);
					t_leg = now;
					creep_next = false;
					Lift_Set(true);
					st = ST_RELIFT;
					t_state = now;
				}
			}
			break;
		}

		case ST_RELIFT:
			// Lift back on, let the skirt inflate before moving.
			if (in_state > LIFT_RESPOOL_MS) {
				if (fabsf(target - imu.yaw_deg) < TURN_DONE_DEG) {
					heading = target;
					go_cruise = true;       // already facing the best way
				} else {
					st = ST_ROTATE;
					t_state = now;
					t_stuck = now;
					yaw_stuck = imu.yaw_deg;
					t_kick = 0;
				}
			}
			break;

		case ST_ROTATE: {
			// Turn in place: fan swung to the side, PD only (no integral).
			limit = SERVO_MAX_DEG;
			thrust = THRUST_TURN_PWM;
			float err = target - imu.yaw_deg;

			if (t_kick != 0) {
				// Unstick push: less fan angle, same direction, gets it sliding.
				servo = kick_dir * TURN_PUSH_DEG;
				if ((int32_t)(now - t_kick) >= 0) {
					t_kick = 0;
					t_stuck = now;              // new progress window
					yaw_stuck = imu.yaw_deg;
				}
			} else {
				servo = Heading_Control(target, false, false);
				// Never let the fan angle fall so low that friction wins.
				if (fabsf(err) > TURN_DONE_DEG) {
					if (err > 0.0f && servo <  TURN_MIN_SERVO_DEG) servo =  TURN_MIN_SERVO_DEG;
					if (err < 0.0f && servo > -TURN_MIN_SERVO_DEG) servo = -TURN_MIN_SERVO_DEG;
				}
				// Stall detection: heading must keep moving.
				if ((uint32_t)(now - t_stuck) >= STUCK_CHECK_MS) {
					if (fabsf(imu.yaw_deg - yaw_stuck) < STUCK_MIN_DEG &&
					    fabsf(err) > TURN_DONE_DEG) {
						kick_dir = (err > 0.0f) ? 1.0f : -1.0f;
						t_kick = now + UNSTICK_MS;
						UART_Puts("Stuck: push\r\n");
					}
					t_stuck = now;
					yaw_stuck = imu.yaw_deg;
				}
			}

			if ((fabsf(err) < TURN_DONE_DEG && t_kick == 0) || in_state > TURN_TIMEOUT_MS) {
				t_kick = 0;
				heading = target;
				go_cruise = true;
			}
			break;
		}

		case ST_DONE:
		default:
			Lift_Set(false);
			thrust = 0;
			servo = 0.0f;
			break;
		}

		if (go_cruise) {
			// Common entry to CRUISE (from SPOOL, RELIFT or ROTATE).
			st = ST_CRUISE;
			t_state = now;
			target = heading;
			confirm = 0;
			impact = 0;
			cruise_fresh = 0;
			creep = creep_next;
			creep_pwm = (float)THRUST_CREEP_PWM;
			hull_fix = false;
			creep_next = false;
			v_close = 0.0f;
			prev_fwd = US_NONE_CM;
			t_prog = 0;
			imu.v_lat_mps = 0.0f;
			servo = 0.0f;
			thrust = 0;
		}

		Servo_Set(servo, limit);
		Thrust_Set(thrust);

		if ((uint32_t)(now - t_tel) >= TELEMETRY_MS) {
			t_tel = now;
			Telemetry(st, n_scans, target);
		}
	}
#endif
	return 0;
}
