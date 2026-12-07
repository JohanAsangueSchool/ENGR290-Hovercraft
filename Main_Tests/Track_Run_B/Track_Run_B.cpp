/*
 * ENGR290 - Team 11 - TRACK RUN B
 *
 * Same hardware and drivers as Track_Run, simpler algorithm: no state
 * machine, the run is a plain sequence that repeats at every wall:
 *
 *   CRUISE  forward on the heading (gyro), full thrust, until the wall
 *           ahead is US_CRUISE_STOP_CM away. Lift + thrust are cut EARLY by
 *           the predicted slide (measured speed, learned braking), so the
 *           craft STOPS there. Stopped too far: creep (slow) the rest.
 *           Stalled on the way (speed ~0, e.g. rubbing a side wall):
 *           sweep all fan angles, move toward the clearest valid way,
 *           back onto the heading, cruise on.
 *   At a LANE END (heading = lane heading):
 *   SCAN    craft resting: look left and right (fan + US at +-90 deg).
 *           The side with the most free way is chosen.
 *   At the CROSSING END (heading = lane heading +-90, half a U-turn done):
 *           no scan: the other 90 deg the SAME way completes the 180.
 *   ROTATE  90 deg, fan at a full 90 deg. Lift + thrust are cut when the
 *           yaw rate says the craft will coast to exactly 90 deg (the coast
 *           is measured every time to learn the braking). The rotation is
 *           measured with the IMU from the yaw at its start (raw, no wrap):
 *           once stopped, more than TURN_OK_DEG off -> correction spin.
 *           No US / scan is used during a rotation.
 *   ...back to CRUISE on the new heading (old heading +-90: no drift adds
 *   up from one turn to the next).
 *
 * The run ends at the lane end after TOTAL_UTURNS U-turns, or when a
 * scan finds no free side, or after RUN_MAX_MS.
 *
 * Hardware (same wiring as Track_Run)
 *   Lift fan   PD4 (on/off)          Thrust fan  PD6 / OC0A (PWM)
 *   Servo      PB1 / OC1A            HC-SR04     TRIG PB5, ECHO PD3 (INT1)
 *   MPU-6050   SDA PC4 / SCL PC5     Finish LED  PB3
 *   The thrust fan is on the servo and the US sensor is on the fan: the
 *   sensor always looks the way the fan points ("beam").
 *
 * Angle convention: yaw from the gyro, "+" = the way yaw increases.
 * beam = direction of the fan / US sensor relative to the nose, same sign.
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
#include <avr/pgmspace.h>

/* ============================================================
   MODE
   0 = track run
   1 = bench test: fans OFF, the servo holds the beam on the start heading,
       everything is printed. Check the signs below before the first run.
   ============================================================ */
#define APP_MODE                0

/* ============================================================
   RUN
   ============================================================ */
#define TOTAL_UTURNS            3           // U-turns (2 x 90 deg each); at the lane
                                            // end after the last one: finished
#define RUN_MAX_MS              180000UL    // competition limit: stop everything

/* ============================================================
   PINS
   ============================================================ */
#define LIFT_FAN_PIN            PD4
#define THRUST_FAN_PIN          PD6         // OC0A
#define SERVO_PIN               PB1         // OC1A
#define US_TRIG_PIN             PB5
#define US_ECHO_PIN             PD3         // INT1
#define FINISH_LED              PB3
#define INVERT_LIFT_FAN         0           // 1 if LOW turns the lift fan on

/* ============================================================
   SIGNS (check with APP_MODE 1)
   ============================================================ */
// Servo angle = BEAM_SERVO_SIGN * beam.
// Check: rotate the craft by hand, the fan must keep pointing the same way.
#define BEAM_SERVO_SIGN         (-1)
#define GYRO_Z_SIGN             1
// Fan side used to rotate toward a side: +1 = fan on THAT side (fan in
// front, pulling the nose round). Wrong: the first rotation notices it
// turns the wrong way, flips it and keeps the flipped value.
#define TURN_FAN_SIGN           1

// Accelerometer axes (0 = ax, 1 = ay, 2 = az) and signs.
// "+ side" = the side the nose goes to when yaw INCREASES.
// Raise the + side of the craft: printed alat must go POSITIVE.
// Raise the nose (fan side):      printed afwd must go POSITIVE.
#define ACC_LAT_AXIS            1
#define ACC_LAT_SIGN            1
#define ACC_FWD_AXIS            0
#define ACC_FWD_SIGN            1

/* ============================================================
   SERVO (HS-311: 10 us per deg)
   ============================================================ */
#define SERVO_CENTER_US         1500
#define SERVO_US_PER_DEG        10
#define SERVO_TRIM_DEG          0.0f        // so the fan pushes straight at 0
#define SERVO_MS_PER_DEG        4.0f        // travel time with the fan (~350 ms / 90 deg)
#define SERVO_MIN_SETTLE_MS     60U

/* ============================================================
   THRUST (PWM 0..255)
   ============================================================ */
#define THRUST_CRUISE_PWM       255U
#define THRUST_TURN_PWM         255U
#define CREEP_PWM_START         150.0f      // slow drives: start value, then
#define CREEP_PWM_MIN           70.0f       // adjusted to hold the speed below
#define CREEP_PWM_STEP          8.0f        // per US reading (~60 ms)
#define CREEP_V_MPS             0.20f       // creeping the last cm to the wall

/* ============================================================
   LIFT
   ============================================================ */
#define LIFT_SPOOL_MS           1000U       // first lift-off (skirt inflation)
#define HOVER_ZERO_MS           500U        // last part of it: re-zero the accelerometer
#define RELIFT_MS               250U        // lift back on before thrust

/* ============================================================
   CRUISE STEERING (beam in deg)
   ============================================================ */
#define CRUISE_MAX_BEAM_DEG     40.0f
#define KD_YAW                  0.10f       // beam deg per deg/s (damps hull swing)
#define HULL_MAX_DEG            30.0f       // hull this far off: stronger correction
#define HULL_OK_DEG             10.0f       // ... until back within this
#define HULL_FIX_GAIN           2.0f
// CRUISE only trusts the wall stop / impact / stall checks once the hull
// is within CRUISE_ALIGN_DEG of the heading (or after CRUISE_ALIGN_MAX_MS).
#define CRUISE_ALIGN_DEG        20.0f
#define CRUISE_ALIGN_MAX_MS     2500U

/* ============================================================
   LATERAL DRIFT (accelerometer, along the heading)
   The fan is tilted into the drift by
       -(K_LAT_V * v_lat + K_LAT_Y * y_lat), clamped to LAT_MAX_DEG.
   Set K_LAT_V and K_LAT_Y to 0 to disable.
   ============================================================ */
#define K_LAT_V_DEG_PER_MPS     30.0f
#define K_LAT_Y_DEG_PER_M       20.0f
#define LAT_MAX_DEG             8.0f
#define LAT_V_TAU_S             1.5f
#define LAT_Y_TAU_S             4.0f
#define LAT_DEADBAND_G          0.03f
#define LAT_SETTLE_MS           500U        // ignored right after starting a cruise

/* ============================================================
   WALL STOP (distance seen BY THE SENSOR, cm)
   Lift + thrust are cut when  distance - slide <= US_CRUISE_STOP_CM,
       slide = v * BRAKE_LAG_S + v^2 / (2 * brake_a)
   v measured with the US, brake_a learned after every stop.
   ============================================================ */
#define US_CRUISE_STOP_CM       35.0f       // wanted REST distance from the wall
#define STOP_TOL_CM             12.0f       // stopped farther than STOP + TOL: creep
#define CREEP_MAX_MS            5000U
#define MAX_TRIES               3U          // creep attempts per wall
#define US_BEAM_VALID_DEG       15.0f       // ignore the US when the beam is this far
                                            // off the axis (it would see a side wall)
#define US_FRESH_PINGS          4U          // new pings after a servo move (median of 3)

// CRUISE_USE_SPEED 1: cut early by the slide predicted from the US speed
// (v * BRAKE_LAG_S + v^2 / 2a, a learned after every stop).
// 0: cut a fixed CRUISE_FIXED_SLIDE_CM before the stop distance, no
// learning (the speed is still measured for the stall detection).
#define CRUISE_USE_SPEED        1
#define CRUISE_FIXED_SLIDE_CM   20.0f
#define BRAKE_A_INIT            1.0f        // m/s^2 (cautious: stopping short only
                                            // costs a creep, a late brake a wall hit)
#define BRAKE_A_MIN             0.4f
#define BRAKE_A_MAX             5.0f
#define BRAKE_LAG_S             0.25f       // US delay (median of 3 + speed filter)
                                            // + skirt collapse
// A slide that ended ON the wall (impact, or stopped closer than
// WALL_CONTACT_CM) is cut short by the wall: learning from it would make
// the braking look stronger and the next brake even later. Instead the
// braking estimate is lowered by IMPACT_BRAKE_FACTOR (brake earlier).
#define WALL_CONTACT_CM         15.0f
#define IMPACT_BRAKE_FACTOR     0.7f
#define V_MAX_MPS               3.0f

// "Still": after every cut of lift + thrust (end of a cruise, end of a
// rotation) and before every scan, the run waits until the craft has
// really stopped: IMU quiet (rotation + accelerations) for STILL_HOLD_MS,
// and, when the US looks at the wall ahead, its distance steady.
#define STILL_RATE_DPS          5.0f
#define STILL_ACC_G             0.08f
#define STILL_US_CM             2.0f
#define STILL_HOLD_MS           300U
#define BRAKE_MIN_MS            300U
#define STILL_MAX_MS            10000U      // safety only (sensor stuck): go on anyway

/* ============================================================
   SCAN (craft resting, fan + US looking at +-90 deg)
   ============================================================ */
#define SIDE_OPEN_MIN_CM        45.0f       // best side must be farther than this,
                                            // else no free way: end of the run
#define SCAN_LOOK_MAX_MS        1500U       // per side
#define SCAN_DELAY_MS           800U        // extra wait once still, before the
                                            // servo sweeps (rotation really over)
#define ROT_END_DELAY_MS        500U        // extra wait after a rotation, before
                                            // anything else starts
// A side with NO echo counts as blocked (0 cm): a wall very close or at an
// angle often returns no echo, while a real opening (a lane, <= 2.4 m)
// always gives one. (Counting it as wide open made the craft turn into
// the blocked side.)

/* ============================================================
   ROTATE 90 deg
   Lift + thrust cut when the remaining angle <= lead, from the yaw rate r:
       lead = r * TURN_LAG_S + r^2 / (2 * turn_alpha)
   r * TURN_LAG_S: the fans keep pushing while they spin down.
   r^2 / (2 alpha): coasting while the skirt friction stops the rotation.
   turn_alpha is LEARNED after every rotation from the gyro (angle covered
   between the cut and the stop).
   ============================================================ */
// TURN_USE_RATE 1: cut when the coast predicted from the IMU yaw rate and
// yaw acceleration reaches the target (turn_alpha learned every turn).
// 0: cut a fixed TURN_FIXED_LEAD_DEG before the target (at most half of
// the spin, so small corrections still move), no learning.
#define TURN_USE_RATE           1
#define TURN_FIXED_LEAD_DEG     30.0f
#define TURN_BEAM_DEG           90.0f       // fan angle while rotating (full)
#define TURN_DONE_DEG           3.0f        // remaining angle: cut anyway
#define TURN_LAG_S              0.25f
#define YAW_ACC_FILTER          0.2f        // yaw acceleration low-pass (per 10 ms)
#define TURN_ALPHA_INIT_DPS2    300.0f      // first guess of the rotation braking
                                            // (low = cut early: stopping short is
                                            // fixed by a small correction spin,
                                            // over-turning needs a reverse spin)
#define TURN_ALPHA_MIN_DPS2     100.0f
#define TURN_ALPHA_MAX_DPS2     3000.0f
#define TURN_LEAD_MAX_DEG       60.0f       // safety cap on the lead
// Closed loop on the IMU yaw: after each cut + coast the error is checked;
// more than TURN_OK_DEG off -> another (correction) spin toward the target.
// CRUISE only starts once the IMU says the rotation is done.
#define TURN_OK_DEG             5.0f
#define TURN_CRUISE_MAX_DEG     120.0f      // over-turn never spun back right away;
                                            // turned up to this: CRUISE steering takes
                                            // it out. More: look ahead, wall < STOP ->
                                            // second turn, else spin back to the heading.
                                            // An under-turn is always corrected.
#define TURN_MAX_SPINS          5U
#define TURN_FINE_DEG           30.0f       // error below this: gentler correction
#define TURN_FINE_PWM           170U
#define TURN_WRONG_DEG          25.0f       // rotating away this much under thrust
#define TURN_WRONG_DPS          20.0f       // ... and still at this rate: flip the
                                            // fan side (a short wobble when the
                                            // lift fan starts must not flip it)
#define TURN_TIMEOUT_MS         5000U
// Stuck while rotating (the only wall check during a rotation): yaw
// changed less than TURN_STALL_DEG in TURN_STALL_MS under thrust -> stop,
// get off the wall (forward), then rotate on toward the target.
#define TURN_STALL_MS           250U
#define TURN_SPINUP_MS          1000U       // first window starts this long after thrust
                                            // on (fan spin-up: ~0 deg moved, not stuck)
#define TURN_STALL_DEG          0.25f
#define ROT_STUCK_CRUISE_DEG    45.0f       // stuck after rotating less than this (from
                                            // the start of the rotation): escape + keep
                                            // rotating; more: stop, CRUISE steers onto
                                            // the target angle
#define COAST_STOP_DPS          5.0f        // rotation below this = stopped
#define COAST_MAX_MS            1500U       // coast measured this long at most (learning
                                            // only; the run waits for Wait_Still)

/* ============================================================
   IMPACT (backup of the US wall stop)
   IMU jolt while the wall ahead is close = reached the wall: stop + scan.
   ============================================================ */
#define IMPACT_ENABLE           1
#define IMPACT_G                0.60f       // |forward accel| jolt (g)
#define IMPACT_COUNT            2U          // consecutive IMU samples (10 ms apart)
#define IMPACT_NEAR_CM          90.0f       // only believed when the last US reading
                                            // said the wall was this close (the 1-3 mm
                                            // obstacle strips also jolt the craft)
// Stuck while rotating (TURN_STALL_*): go forward a little to get off the
// wall, then finish the rotation.
#define ROT_ESC_PWM            170U        // forward escape thrust
#define ROT_ESC_CM              15.0f       // drive this much closer to the wall ahead
#define ROT_ESC_MIN_CM          25.0f       // ... but never closer than this
#define ROT_ESC_MAX_MS          1500U       // escape drive time limit

/* ============================================================
   RE-CENTRING (stalled in CRUISE, e.g. rubbing a side wall)
   After REPOS_AFTER_MS of cruise: speed below REPOS_V_STALL_MPS for
   REPOS_HOLD_MS -> stop, sweep the US over all fan angles, rotate toward
   the direction with the longest VALID clear distance (an echo; no echo
   is not trusted), drive REPOS_MOVE_CM that way, rotate back, cruise on.
   ============================================================ */
#define REPOS_ENABLE            1
#define REPOS_AFTER_MS          3000U
#define REPOS_V_STALL_MPS       0.10f
#define REPOS_HOLD_MS           3000U       // stalled this long before the sweep
#define REPOS_SWEEP_MAX_DEG     60.0f       // sweep -max..+max around the nose
#define REPOS_SWEEP_STEP_DEG    15.0f
#define REPOS_VALID_MIN_CM      5.0f        // shorter readings are not valid
#define REPOS_MOVE_CM           30.0f       // drive this far toward the clear way
#define REPOS_GAP_CM            25.0f       // ... but stop this far from what it sees
#define REPOS_V_MPS             0.3f
#define REPOS_MIN_FWD_CM        50.0f       // only while the wall ahead is farther
#define REPOS_MAX_MS            3000U
#define REPOS_ACC_G             0.1f       // stall only counted while the forward accel
                                            // (filtered) stays below this: steady or
                                            // slowing, not still speeding up
#define ACC_FWD_FILTER          0.1f        // low-pass of the forward accel (per 10 ms)
#define REPOS_MAX_PER_CRUISE    3U

/* ============================================================
   IMU
   ============================================================ */
#define MPU_ADDR                0x68
#define ACC_LSB_PER_G           16384.0f    // +-2 g
#define GYRO_LSB_PER_DPS        65.5f       // +-500 deg/s
#define GRAVITY                 9.80665f
#define CAL_SAMPLES             300U
#define CAL_MAX_STD_DPS         0.5f        // gyro noise above this: craft moved, redo
#define CAL_TRIES               5U
#define TWI_TIMEOUT             20000U

/* ============================================================
   US / UART / LOOP
   ============================================================ */
#define US_PERIOD_MS            60U
#define US_ECHO_TIMEOUT_US      30000U
#define US_NONE_CM              999.0f

#define UART_BAUD               9600UL
#define UBRR_VALUE              (((F_CPU + 4UL * UART_BAUD) / (8UL * UART_BAUD)) - 1UL)
#define TX_BUF_SIZE             256U
#define TELEMETRY_MS            150U

#define LOOP_MS                 10U
#define START_DELAY_MS          1000U       // after reset: let go of the craft

#define DEG2RAD                 0.0174533f

/* ============================================================
   UART (interrupt driven, never blocks: drops when full)
   ============================================================ */
static volatile char tx_buf[TX_BUF_SIZE];
static volatile uint8_t tx_head = 0, tx_tail = 0;
static FILE uart_out;                       // printf stream into tx_buf
static int UART_Stream_Put(char c, FILE *f);

static void UART_Init(void)
{
	UBRR0H = (uint8_t)(UBRR_VALUE >> 8);
	UBRR0L = (uint8_t)UBRR_VALUE;
	UCSR0A = (1 << U2X0);
	UCSR0B = (1 << TXEN0);
	UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
	fdev_setup_stream(&uart_out, UART_Stream_Put, NULL, _FDEV_SETUP_WRITE);
}

ISR(USART_UDRE_vect)
{
	if (tx_head == tx_tail) { UCSR0B &= ~(1 << UDRIE0); return; }
	UDR0 = tx_buf[tx_tail];
	tx_tail = (uint8_t)((tx_tail + 1U) & (TX_BUF_SIZE - 1U));
}

static void UART_Put(char c)
{
	uint8_t next = (uint8_t)((tx_head + 1U) & (TX_BUF_SIZE - 1U));
	if (next == tx_tail) return;            // buffer full: dropped
	tx_buf[tx_head] = c;
	tx_head = next;
	UCSR0B |= (1 << UDRIE0);
}

// The message texts stay in FLASH (PSTR): in RAM they took more than half
// of the 2 KB and left too little stack. UART_Puts("...") and
// UART_Printf("...", ...) below are macros that add the PSTR.
static void UART_Puts_P(const char *s_P)
{
	char c;
	while ((c = (char)pgm_read_byte(s_P++)) != 0) UART_Put(c);
}

// printf style, integers only (no %f on AVR). %s arguments are RAM strings.
// The one formatting helper for every message: the characters go straight
// into the UART ring buffer through a stdio stream, so there is no format
// buffer at all (the old 80-byte stack buffer is gone).
static int UART_Stream_Put(char c, FILE *f)
{
	(void)f;
	UART_Put(c);
	return 0;
}

static void UART_Printf_P(const char *fmt_P, ...)
{
	va_list ap;
	va_start(ap, fmt_P);
	vfprintf_P(&uart_out, fmt_P, ap);
	va_end(ap);
}

#define UART_Puts(s)            UART_Puts_P(PSTR(s))
#define UART_Printf(fmt, ...)   UART_Printf_P(PSTR(fmt), ##__VA_ARGS__)

/* ============================================================
   LIFT FAN (on/off)
   ============================================================ */
static void Lift_Set(bool on)
{
#if INVERT_LIFT_FAN
	on = !on;
#endif
	if (on) PORTD |=  (1 << LIFT_FAN_PIN);
	else    PORTD &= ~(1 << LIFT_FAN_PIN);
}

/* ============================================================
   THRUST FAN (Timer0 fast PWM, OC0A)
   ============================================================ */
static void Thrust_Init(void)
{
	DDRD |= (1 << THRUST_FAN_PIN);
	PORTD &= ~(1 << THRUST_FAN_PIN);
	TCCR0A = (1 << WGM01) | (1 << WGM00);
	TCCR0B = (1 << CS01) | (1 << CS00);     // ~976 Hz
	OCR0A = 0;
}

static void Thrust_Set(uint8_t pwm)
{
	if (pwm == 0U) {
		TCCR0A &= ~(1 << COM0A1);           // OCR0A = 0 still gives a spike
		PORTD &= ~(1 << THRUST_FAN_PIN);
	} else {
		OCR0A = pwm;
		TCCR0A |= (1 << COM0A1);
	}
}

/* ============================================================
   SERVO (Timer1, 50 Hz, 0.5 us ticks) - also the US time base
   ============================================================ */
static volatile uint32_t t1_ovf = 0;
ISR(TIMER1_OVF_vect) { t1_ovf++; }

static float beam_cmd = 0.0f;               // last commanded beam (deg)

static void Servo_Init(void)
{
	DDRB |= (1 << SERVO_PIN);
	ICR1 = 39999;
	TCCR1A = (1 << COM1A1) | (1 << WGM11);
	TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);
	OCR1A = SERVO_CENTER_US * 2;
	TIMSK1 |= (1 << TOIE1);
}

// beam: fan direction relative to the nose (deg, yaw sign), clamped to +-limit.
static void Beam_Set(float beam, float limit)
{
	if (limit > 90.0f) limit = 90.0f;
	if (beam >  limit) beam =  limit;
	if (beam < -limit) beam = -limit;
	beam_cmd = beam;
	float a = (float)BEAM_SERVO_SIGN * beam + SERVO_TRIM_DEG;
	if (a >  90.0f) a =  90.0f;
	if (a < -90.0f) a = -90.0f;
	uint16_t t = (uint16_t)(((float)SERVO_CENTER_US + a * (float)SERVO_US_PER_DEG) * 2.0f);
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { OCR1A = t; }
}

/* ============================================================
   HC-SR04 (runs in the background, as in Test_Manual)
   Timer2 ISR (1 ms) pings every US_PERIOD_MS, INT1 times the echo.
   ============================================================ */
#define US_NONE             0xFFFFU

// Only IN-RANGE echoes are kept (last 3). Out-of-range pings (no echo or
// > US_RANGE_MAX_CM) are ignored, unless US_OOR_RUN of them come in a row:
// then the distance IS out of range.
#define US_RANGE_MAX_CM     400U
#define US_OOR_RUN          3U
static volatile uint16_t us_echo[3] = { US_NONE, US_NONE, US_NONE };
static volatile uint8_t us_idx = 0;
static volatile uint8_t us_valid_n = 0;     // in-range echoes stored (0..3)
static volatile uint8_t us_oor = 0;         // out-of-range pings in a row
static volatile uint8_t us_count = 0;       // +1 per ping (servo look timing)
static volatile uint8_t us_res = 0;         // +1 per USED result (in-range echo, or
                                            // out of range confirmed): "new reading"
static volatile uint32_t echo_rise = 0;
static volatile bool echo_rise_seen = false;
static volatile bool echo_got = false;
static volatile uint32_t ms_ticks = 0;

static uint32_t T1_Ticks_ISR(void)
{
	uint16_t tcnt = TCNT1;
	uint32_t ovf = t1_ovf;
	if ((TIFR1 & (1 << TOV1)) && tcnt < 20000U) ovf++;
	return ovf * 40000UL + tcnt;
}

static uint32_t T1_Ticks(void)
{
	uint32_t t;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { t = T1_Ticks_ISR(); }
	return t;
}

static void US_Store(uint16_t w)
{
	if (w == US_NONE || w / 58U > US_RANGE_MAX_CM) {
		if (us_oor < 255U) us_oor++;            // ignored (unless it lasts)
		if (us_oor >= US_OOR_RUN) us_res++;     // confirmed: out of range
	} else {
		us_oor = 0;
		us_echo[us_idx] = w;
		us_idx = (uint8_t)((us_idx + 1U) % 3U);
		if (us_valid_n < 3U) us_valid_n++;
		us_res++;
	}
	us_count++;
}

// Count of used results (changes = a new reading for the logic).
static uint8_t US_Results(void)
{
	uint8_t c;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { c = us_res; }
	return c;
}

// Forget the stored echoes (the beam moved: they are from elsewhere).
static void US_Clear(void)
{
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { us_valid_n = 0; us_oor = 0; }
}

ISR(INT1_vect)
{
	uint32_t t = T1_Ticks_ISR();
	if (PIND & (1 << US_ECHO_PIN)) {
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

ISR(TIMER2_COMPA_vect)
{
	static uint8_t ms = 0, busy = 0;
	ms_ticks++;
	if (++ms < US_PERIOD_MS) return;
	if ((PIND & (1 << US_ECHO_PIN)) && busy < 250U) { busy++; ms = US_PERIOD_MS; return; }
	busy = 0;
	ms = 0;
	if (!echo_got) US_Store(US_NONE);
	echo_got = false;
	echo_rise_seen = false;
	PORTB |= (1 << US_TRIG_PIN);
	_delay_us(12);
	PORTB &= ~(1 << US_TRIG_PIN);
}

static void US_Init(void)
{
	DDRB |= (1 << US_TRIG_PIN);
	DDRD &= ~(1 << US_ECHO_PIN);
	EICRA |= (1 << ISC10);                  // INT1 any edge
	EIMSK |= (1 << INT1);
	TCCR2A = (1 << WGM21);                  // CTC 1 ms
	TCCR2B = (1 << CS22);
	OCR2A = 249;
	TIMSK2 = (1 << OCIE2A);
}

// Median of the last in-range echoes (up to 3). 999 = out of range
// (US_OOR_RUN out-of-range pings in a row) or no echo yet.
static float US_ReadCm(void)
{
	uint16_t v[3];
	uint8_t n, oor, idx;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		n = us_valid_n; oor = us_oor; idx = us_idx;
		v[0] = us_echo[0]; v[1] = us_echo[1]; v[2] = us_echo[2];
	}
	if (oor >= US_OOR_RUN || n == 0) return US_NONE_CM;
	// Keep the n newest (the ring writes at idx next).
	if (n < 3) {
		uint16_t t[2];
		for (uint8_t i = 0; i < n; i++) t[i] = v[(uint8_t)((idx + 3U - 1U - i) % 3U)];
		v[0] = t[0];
		if (n == 2) v[1] = t[1];
	}
	uint16_t m;
	if (n == 1) {
		m = v[0];
	} else if (n == 2) {
		m = (uint16_t)(((uint32_t)v[0] + v[1]) / 2U);
	} else {
		uint16_t a = v[0], b = v[1], c = v[2];
		if (a > b) { uint16_t t = a; a = b; b = t; }
		if (b > c) b = c;
		m = (a > b) ? a : b;
	}
	return (float)m / 58.0f;
}

static uint8_t US_Count(void)
{
	uint8_t c;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { c = us_count; }
	return c;
}

static uint32_t millis(void)
{
	uint32_t m;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { m = ms_ticks; }
	return m;
}

/* ---- "look" = move the beam, then wait for readings from there ---- */
static uint32_t look_ready_ms = 0;
static uint8_t look_mark = 0;
static bool look_marked = false;

static void Look_Start(float beam, float limit, uint32_t now)
{
	float travel = fabsf(beam - beam_cmd);
	Beam_Set(beam, limit);
	look_ready_ms = now + SERVO_MIN_SETTLE_MS + (uint32_t)(travel * SERVO_MS_PER_DEG);
	look_marked = false;
}

// True once US_FRESH_PINGS pings were taken after the servo got there.
static bool Look_Done(uint32_t now)
{
	if ((int32_t)(now - look_ready_ms) < 0) return false;
	if (!look_marked) {
		US_Clear();                             // echoes from the old direction out
		look_mark = US_Count();
		look_marked = true;
		return false;
	}
	return (uint8_t)(US_Count() - look_mark) >= US_FRESH_PINGS;
}

/* ============================================================
   MPU-6050
   ============================================================ */
typedef struct {
	float yaw_deg;      // continuous (not wrapped)
	float rate_dps;
	float a_lat_g;      // body, + = toward the + side
	float a_fwd_g;      // body, + = toward the nose
	float v_lat_mps;    // along the LANE axis, + = drifting to the + side
	float y_lat_m;      // side offset estimate since the lane start
} imu_t;

static imu_t imu;
static bool mpu_ok = false;
static float gyro_bias_z = 0.0f, acc_bias_lat = 0.0f, acc_bias_fwd = 0.0f;  // raw LSB
static uint32_t imu_t_last = 0;
static bool imu_started = false;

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

static bool IMU_Init(void)
{
	TWSR = 0x00;
	TWBR = 72;                              // 100 kHz
	TWCR = (1 << TWEN);
	_delay_ms(100);
	mpu_ok = MPU_Write(0x6B, 0x01) &&       // wake, PLL on X gyro
	         MPU_Write(0x1A, 0x03) &&       // DLPF 44 Hz
	         MPU_Write(0x1B, 0x08) &&       // +-500 deg/s
	         MPU_Write(0x1C, 0x00) &&       // +-2 g
	         MPU_Write(0x19, 0x09);         // 100 Hz
	return mpu_ok;
}

// Gyro + accelerometer bias, craft still with the fans off. The gyro noise
// is checked: if the craft moved during the measurement, it is redone.
static bool IMU_Calibrate(void)
{
	for (uint8_t attempt = 0; attempt < CAL_TRIES; attempt++) {
		int16_t raw[7];
		float sg = 0.0f, sg2 = 0.0f, sl = 0.0f, sf = 0.0f;
		uint16_t n = 0;
		for (uint16_t i = 0; i < CAL_SAMPLES; i++) {
			if (MPU_ReadRaw(raw)) {
				float g = (float)raw[6];
				sg += g; sg2 += g * g;
				sl += (float)raw[ACC_LAT_AXIS];
				sf += (float)raw[ACC_FWD_AXIS];
				n++;
			}
			_delay_ms(5);
		}
		if (n < CAL_SAMPLES / 2U) return false;
		float mean = sg / (float)n;
		float var = sg2 / (float)n - mean * mean;
		float std_dps = sqrtf(var > 0.0f ? var : 0.0f) / GYRO_LSB_PER_DPS;
		if (std_dps <= CAL_MAX_STD_DPS) {
			gyro_bias_z  = mean;
			acc_bias_lat = sl / (float)n;
			acc_bias_fwd = sf / (float)n;
			imu.yaw_deg = 0.0f;
			imu_started = false;
			return true;
		}
		UART_Printf("Moved during calibration (%d mdps), again\r\n", (int)(std_dps * 1000.0f));
	}
	return false;
}

// lane_hdg: lane axis, the side drift is measured perpendicular to it.
static void IMU_Update(float lane_hdg)
{
	int16_t raw[7];
	if (!mpu_ok || !MPU_ReadRaw(raw)) return;

	uint32_t now = T1_Ticks();
	float dt = imu_started ? (float)(now - imu_t_last) * 0.5e-6f : 0.0f;
	if (dt > 0.1f) dt = 0.1f;
	imu_t_last = now;
	imu_started = true;

	imu.rate_dps = (float)GYRO_Z_SIGN * ((float)raw[6] - gyro_bias_z) / GYRO_LSB_PER_DPS;
	imu.yaw_deg += imu.rate_dps * dt;
	imu.a_lat_g = (float)ACC_LAT_SIGN * ((float)raw[ACC_LAT_AXIS] - acc_bias_lat) / ACC_LSB_PER_G;
	imu.a_fwd_g = (float)ACC_FWD_SIGN * ((float)raw[ACC_FWD_AXIS] - acc_bias_fwd) / ACC_LSB_PER_G;

	// Side acceleration along the lane: a hull yawed e off the lane puts
	// sin(e) of the forward push sideways in the body frame.
	float e = (imu.yaw_deg - lane_hdg) * DEG2RAD;
	float al = imu.a_lat_g * cosf(e) + imu.a_fwd_g * sinf(e);
	if (fabsf(al) < LAT_DEADBAND_G) al = 0.0f;
	imu.v_lat_mps += (al * GRAVITY - imu.v_lat_mps / LAT_V_TAU_S) * dt;
	imu.y_lat_m   += (imu.v_lat_mps - imu.y_lat_m / LAT_Y_TAU_S) * dt;
}

/* ============================================================
   STEERING
   ============================================================ */
static bool hull_fix = false;

// a - b wrapped to -180..+180 deg. The yaw is continuous (not wrapped):
// without this, a heading 360 deg away would make the craft spin a full
// extra turn to "unwind" it.
static float AngleDiff(float a, float b)
{
	float d = fmodf(a - b, 360.0f);
	if (d >  180.0f) d -= 360.0f;
	if (d < -180.0f) d += 360.0f;
	return d;
}

// Beam that keeps the fan (and US) on hdg_cmd. ref_hdg = axis the hull
// should follow; far off it -> stronger correction.
static float Steer(float hdg_cmd, float ref_hdg)
{
	float e = AngleDiff(hdg_cmd, imu.yaw_deg);
	float hull = AngleDiff(ref_hdg, imu.yaw_deg);
	if (!hull_fix && fabsf(hull) > HULL_MAX_DEG) hull_fix = true;
	if ( hull_fix && fabsf(hull) < HULL_OK_DEG)  hull_fix = false;
	return (hull_fix ? HULL_FIX_GAIN : 1.0f) * e - KD_YAW * imu.rate_dps;
}

// Heading offset (deg) that tilts the thrust into the side drift.
static float Lat_Offset(void)
{
	float off = -(K_LAT_V_DEG_PER_MPS * imu.v_lat_mps + K_LAT_Y_DEG_PER_M * imu.y_lat_m);
	if (off >  LAT_MAX_DEG) off =  LAT_MAX_DEG;
	if (off < -LAT_MAX_DEG) off = -LAT_MAX_DEG;
	return off;
}

static void Lat_Reset(void) { imu.v_lat_mps = 0.0f; imu.y_lat_m = 0.0f; }

// Distance along axis_hdg (cm). False when the beam is too far off it.
static bool Fwd_Cm(float axis_hdg, float *out)
{
	float dev = AngleDiff(imu.yaw_deg + beam_cmd, axis_hdg);
	if (fabsf(dev) > US_BEAM_VALID_DEG) return false;
	float d = US_ReadCm();
	*out = (d >= US_NONE_CM) ? US_NONE_CM : d * cosf(dev * DEG2RAD);
	return true;
}

/* ============================================================
   SPEED (closing speed on what is ahead, from the US)
   ============================================================ */
static float sp_d[4];
static uint32_t sp_t[4];
static uint8_t sp_n = 0;
static float v_close = 0.0f;
static float brake_a = BRAKE_A_INIT;

static void Speed_Reset(void) { sp_n = 0; v_close = 0.0f; }

static void Speed_Add(float d, uint32_t now)
{
	if (d >= US_NONE_CM) { sp_n = 0; return; }
	for (uint8_t i = 0; i < 3; i++) { sp_d[i] = sp_d[i + 1]; sp_t[i] = sp_t[i + 1]; }
	sp_d[3] = d; sp_t[3] = now;
	if (sp_n < 4) sp_n++;
	if (sp_n < 2) return;                       // usable from 2 readings (short crossing)
	uint8_t k = (uint8_t)(4U - sp_n);           // oldest stored reading
	float dt = (float)(sp_t[3] - sp_t[k]) * 0.001f;
	if (dt < 0.05f) return;
	float v = (sp_d[k] - sp_d[3]) * 0.01f / dt;
	if (v < 0.0f) v = 0.0f;
	if (v > V_MAX_MPS) return;                  // absurd: skip
	v_close = 0.5f * v_close + 0.5f * v;
}

// Distance (cm) the craft still slides after lift + thrust off.
static float Slide_Cm(float v)
{
	return (v * BRAKE_LAG_S + v * v / (2.0f * brake_a)) * 100.0f;
}


/* ============================================================
   RUN HELPERS
   Every step of the run is a plain loop calling Tick(): it waits for the
   next 10 ms step, reads the IMU + US, checks the run time and prints the
   telemetry. Thrust / lift / servo are set by the step itself.
   ============================================================ */
static uint8_t thrust = 0;
static float fwd = US_NONE_CM;          // distance ahead along axis_hdg (cm)
static bool fwd_ok = false;             // beam close enough to axis_hdg to trust it
static float axis_hdg = 0.0f;           // axis the distance ahead is measured along
static bool us_new = false;             // a new US ping result this step
static uint32_t t_now = 0;
static bool run_over = false;
static uint32_t t_loop = 0, t_tel = 0, t_run = 0;
static uint8_t us_seen = 0;
static const char *phase = "SPOOL";     // telemetry
static uint8_t n_rot = 0;               // 90 deg rotations done
// impact
static bool near_wall = false;          // last US reading ahead < IMPACT_NEAR_CM
static bool slide_hit = false;          // impact while braking
static uint8_t impact_n = 0;
// rotation
static int8_t fan_sign = TURN_FAN_SIGN; // fan side to rotate toward a side (learned)
static float turn_alpha = TURN_ALPHA_INIT_DPS2;     // learned rotation braking
static float yaw_acc = 0.0f;            // yaw acceleration, deg/s^2 (filtered)
static float acc_fwd = 0.0f;            // forward acceleration, g (filtered, + = speeding up)
static bool coast_on = false;
static float coast_r0 = 0.0f, coast_yaw0 = 0.0f, coast_dir = 0.0f;
static float coast_lag = 0.0f;          // part of the coast due to the lag (deg)
static float coast_rend = 0.0f;         // rate once the lag is over (deg/s)
static uint32_t t_coast = 0;

static void Coast_Update(void);

// Next 10 ms step. False once the run time is over.
static bool Tick(void)
{
	uint32_t now;
	do { now = millis(); } while ((uint32_t)(now - t_loop) < LOOP_MS);
	t_loop += LOOP_MS;
	if ((uint32_t)(now - t_loop) > 5U * LOOP_MS) t_loop = now;     // resync
	t_now = now;

	IMU_Update(axis_hdg);
	// Yaw acceleration (deg/s^2, + = yaw rate increasing), low-passed.
	static float rate_prev = 0.0f;
	float acc = (imu.rate_dps - rate_prev) * (1000.0f / (float)LOOP_MS);
	rate_prev = imu.rate_dps;
	yaw_acc += YAW_ACC_FILTER * (acc - yaw_acc);
	acc_fwd += ACC_FWD_FILTER * (imu.a_fwd_g - acc_fwd);
	uint8_t c = US_Results();
	us_new = (c != us_seen);
	us_seen = c;
	fwd = US_NONE_CM;
	fwd_ok = Fwd_Cm(axis_hdg, &fwd);
	Coast_Update();

	if (!run_over && (uint32_t)(now - t_run) >= RUN_MAX_MS) {
		run_over = true;
		UART_Puts("Run time over\r\n");
	}
	if ((uint32_t)(now - t_tel) >= TELEMETRY_MS) {
		t_tel = now;
		UART_Printf("%s R%u y=%d h=%d b=%d f=%d v=%d p=%u\r\n",
		            phase, (unsigned)n_rot,
		            (int)(imu.yaw_deg * 10.0f), (int)(axis_hdg * 10.0f),
		            (int)beam_cmd, fwd_ok ? (int)fwd : -1,
		            (int)(v_close * 100.0f), (unsigned)thrust);
	}
	return !run_over;
}

static void Thrust(uint8_t pwm)
{
	thrust = pwm;
	Thrust_Set(pwm);
}

// Keeps everything updated for ms (outputs unchanged).
static void Wait_Ms(uint32_t ms)
{
	uint32_t t0 = t_now;
	while (Tick() && (uint32_t)(t_now - t0) < ms) {}
}

// Waits until the US readings come from the direction set by Look_Start().
static void Look_Wait(void)
{
	uint32_t t0 = t_now;
	while (Tick() && !Look_Done(t_now) && (uint32_t)(t_now - t0) < SCAN_LOOK_MAX_MS) {}
}

// Speed-controlled slow drive: pwm toward v_ref (v_close from the US).
static float Drive_Speed(float pwm, float v_ref)
{
	if (v_close < 0.7f * v_ref)      pwm += CREEP_PWM_STEP;
	else if (v_close > 1.3f * v_ref) pwm -= CREEP_PWM_STEP;
	if (pwm < CREEP_PWM_MIN) pwm = CREEP_PWM_MIN;
	if (pwm > 255.0f)        pwm = 255.0f;
	return pwm;
}

// IMU jolt while the wall ahead is close = the craft hit the wall.
static bool Impact_Check(void)
{
#if IMPACT_ENABLE
	if (fabsf(imu.a_fwd_g) > IMPACT_G && near_wall) {
		if (++impact_n >= IMPACT_COUNT) { impact_n = 0; return true; }
	} else {
		impact_n = 0;
	}
#endif
	return false;
}

/* ============================================================
   WAIT STILL: the operation started by a cut is really over
   ============================================================ */
// Lift + thrust are already off. Returns once the IMU (rotation and
// accelerations) is quiet for STILL_HOLD_MS and, with watch_us, the US
// distance ahead (beam held on hdg) is steady too. Not before min_ms.
static void Wait_Still(bool watch_us, float hdg, uint32_t min_ms)
{
	uint32_t t0 = t_now, t_still = 0;
	float us_prev = -1.0f;
	uint8_t steady = 0;
	while (Tick()) {
		bool us_still = true;
		if (watch_us) {
			Beam_Set(Steer(hdg, hdg), CRUISE_MAX_BEAM_DEG);    // keep watching the wall
			if (us_new) {
				if (fwd_ok && us_prev >= 0.0f && fabsf(fwd - us_prev) <= STILL_US_CM) {
					if (steady < 255U) steady++;
				} else {
					steady = 0;
				}
				us_prev = fwd_ok ? fwd : -1.0f;
			}
			us_still = !fwd_ok || steady >= 2U;
			if (Impact_Check()) slide_hit = true;   // slid into the wall
		}
		bool imu_still = fabsf(imu.rate_dps) < STILL_RATE_DPS &&
		                 fabsf(imu.a_fwd_g) < STILL_ACC_G && fabsf(imu.a_lat_g) < STILL_ACC_G;
		if (!(us_still && imu_still)) t_still = 0;
		else if (t_still == 0)        t_still = t_now;
		uint32_t in = t_now - t0;
		if (in >= min_ms && t_still != 0 && (uint32_t)(t_now - t_still) >= STILL_HOLD_MS) return;
		if (in >= STILL_MAX_MS) {
			UART_Puts("Still: timeout\r\n");
			return;
		}
	}
}

/* ============================================================
   BRAKE: lift + thrust off (skirt drags) until still
   ============================================================ */
// Returns the distance ahead once still (US_NONE_CM if unknown).
// Learns the braking deceleration brake_a from the slide, except when the
// slide ended on the wall (hit = impact already detected, or one during the
// slide, or stopped closer than WALL_CONTACT_CM): then brake earlier next time.
static float Brake(float hdg, const char *why, bool hit)
{
	phase = "BRAKE";
	Lift_Set(false);
	Thrust(0);
	float d0 = fwd_ok ? fwd : US_NONE_CM;
	float v0 = v_close;
	UART_Printf("Brake (%s) d=%d v=%d slide=%d a=%d\r\n", why, (int)d0,
	            (int)(v0 * 100.0f), (int)Slide_Cm(v0), (int)(brake_a * 100.0f));

	slide_hit = false;
	Wait_Still(true, hdg, BRAKE_MIN_MS);
	bool known = fwd_ok && fwd < US_NONE_CM;
	if (slide_hit || (known && fwd < WALL_CONTACT_CM)) hit = true;

	if (!CRUISE_USE_SPEED) {
		if (hit) UART_Puts("Hit the wall (fixed slide: no learning)\r\n");
	} else if (hit) {
		// The wall cut the slide short: do not learn from it, brake earlier.
		brake_a *= IMPACT_BRAKE_FACTOR;
		if (brake_a < BRAKE_A_MIN) brake_a = BRAKE_A_MIN;
		UART_Printf("Hit the wall: braking estimate lowered, a=%d\r\n", (int)(brake_a * 100.0f));
	} else if (known && d0 < US_NONE_CM && v0 > 0.3f) {
		float slide_m = (d0 - fwd) * 0.01f - v0 * BRAKE_LAG_S;
		if (slide_m > 0.02f) {
			float a = v0 * v0 / (2.0f * slide_m);
			if (a < BRAKE_A_MIN) a = BRAKE_A_MIN;
			if (a > BRAKE_A_MAX) a = BRAKE_A_MAX;
			brake_a = 0.5f * brake_a + 0.5f * a;
		}
	}
	UART_Printf("Stopped d=%d (want %d)\r\n", known ? (int)fwd : -1, (int)US_CRUISE_STOP_CM);
	return known ? fwd : US_NONE_CM;
}

/* ============================================================
   SIDE LOOK (craft resting, lift off)
   ============================================================ */
// Distance (cm) to the wall on side s (+1 / -1), perpendicular to hdg.
// Nothing in range: 400.
static float Look_Side(int8_t s, float hdg)
{
	Look_Start((float)s * 90.0f + AngleDiff(hdg, imu.yaw_deg), 90.0f, t_now);
	Look_Wait();
	float d = US_ReadCm();
	float dev = AngleDiff(imu.yaw_deg + beam_cmd, hdg + (float)s * 90.0f);
	if (d >= US_NONE_CM) {
		d = 0.0f;                           // no echo: blocked (see SCAN settings)
		UART_Printf("  side %d: no echo -> blocked\r\n", (int)s);
	} else {
		d *= cosf(dev * DEG2RAD);
		UART_Printf("  side %d: %d cm\r\n", (int)s, (int)d);
	}
	return d;
}

/* ============================================================
   SCAN: which side has the most free way
   ============================================================ */
// Returns +1 / -1, or 0 when no side is free (end of the run).
// expect != 0 (crossing end, the U-turn continues that way): taken if it is
// free, else the other side if that one is free.
static int8_t Scan(float hdg, int8_t expect)
{
	phase = "SCAN";
	Lift_Set(false);
	Thrust(0);
	// Never sweep the servo while the craft still moves (IMU), then a
	// little extra so the rotation / slide is surely over.
	Wait_Still(false, 0.0f, 0U);
	Wait_Ms(SCAN_DELAY_MS);
	// Look first at the side the fan is already nearer to (shorter swing).
	int8_t first = (beam_cmd >= 0.0f) ? 1 : -1;
	float d_first = Look_Side(first, hdg);
	float d_second = Look_Side((int8_t)-first, hdg);
	float d_pos = (first > 0) ? d_first : d_second;   // side +1
	float d_neg = (first > 0) ? d_second : d_first;   // side -1
	bool free_pos = d_pos > SIDE_OPEN_MIN_CM, free_neg = d_neg > SIDE_OPEN_MIN_CM;

	int8_t side = 0;
	if (expect != 0 && ((expect > 0) ? free_pos : free_neg)) {
		side = expect;
	} else if (free_pos || free_neg) {
		side = (d_pos >= d_neg) ? 1 : -1;   // the most free way
		if (expect != 0) UART_Puts("Expected side blocked: other side\r\n");
	}
	if (side == 0) UART_Printf("No free way (+1: %d, -1: %d cm)\r\n", (int)d_pos, (int)d_neg);
	else           UART_Printf("Free way: side %d (+1: %d, -1: %d cm)\r\n", (int)side, (int)d_pos, (int)d_neg);
	return side;
}

/* ============================================================
   ROTATE 90 deg
   ============================================================ */
// Coast model, from the IMU yaw rate r and yaw acceleration a, both signed
// TOWARD the target (r > 0: turning the right way; a > 0: still speeding
// up). During the lag the fans still push: if it is speeding up, the rate
// keeps growing to r_end = r + a * lag; then the skirt brakes it at alpha.
//     lag part  = r * lag + a * lag^2 / 2       (a counted only if > 0)
//     brake part = r_end^2 / (2 * alpha)
static void Coast_Model(float r, float a, float *lag_part, float *r_end)
{
	if (a < 0.0f) a = 0.0f;
	*lag_part = r * TURN_LAG_S + 0.5f * a * TURN_LAG_S * TURN_LAG_S;
	*r_end = r + a * TURN_LAG_S;
}

// Angle (deg) the craft will still rotate after lift + thrust are cut.
// Turning away from the target (r <= 0): 0.
static float Turn_Lead(float r, float a)
{
	if (r <= 0.0f) return 0.0f;
	float lag_part, r_end;
	Coast_Model(r, a, &lag_part, &r_end);
	float lead = lag_part + r_end * r_end / (2.0f * turn_alpha);
	return (lead > TURN_LEAD_MAX_DEG) ? TURN_LEAD_MAX_DEG : lead;
}

// Lead used by a spin: from the yaw rate (TURN_USE_RATE 1) or fixed (0,
// at most half of the spin's starting angle rem0). r, a: yaw rate and
// acceleration signed toward the target.
static float Spin_Lead(float r, float a, float rem0)
{
#if TURN_USE_RATE
	(void)rem0;
	return Turn_Lead(r, a);
#else
	(void)r; (void)a; (void)Turn_Lead;
	float lead = 0.5f * rem0;
	return (lead > TURN_FIXED_LEAD_DEG) ? TURN_FIXED_LEAD_DEG : lead;
#endif
}

// At the cut: start watching the coast to learn turn_alpha.
static void Coast_Start(void)
{
	coast_r0 = fabsf(imu.rate_dps);
	coast_dir = (imu.rate_dps >= 0.0f) ? 1.0f : -1.0f;
	coast_yaw0 = imu.yaw_deg;
	Coast_Model(coast_r0, coast_dir * yaw_acc, &coast_lag, &coast_rend);
	t_coast = t_now;
	coast_on = (coast_r0 >= 20.0f);         // learn only from a real spin
}

// Once the rotation has stopped, the angle covered since the cut gives the
// real braking: coast = lag part + r_end^2 / (2 alpha).
static void Coast_Update(void)
{
	if (!coast_on) return;
	bool stopped = coast_dir * imu.rate_dps <= COAST_STOP_DPS;
	if (!stopped && (uint32_t)(t_now - t_coast) < COAST_MAX_MS) return;
	coast_on = false;
	float coast = coast_dir * (imu.yaw_deg - coast_yaw0);
	float brake_part = coast - coast_lag;
	if (stopped && brake_part > 2.0f) {
		float a = coast_rend * coast_rend / (2.0f * brake_part);
		if (a < TURN_ALPHA_MIN_DPS2) a = TURN_ALPHA_MIN_DPS2;
		if (a > TURN_ALPHA_MAX_DPS2) a = TURN_ALPHA_MAX_DPS2;
		turn_alpha = 0.5f * turn_alpha + 0.5f * a;
	} else if (stopped) {
		// Stopped within the lag part: braking stronger than assumed.
		turn_alpha *= 1.5f;
		if (turn_alpha > TURN_ALPHA_MAX_DPS2) turn_alpha = TURN_ALPHA_MAX_DPS2;
	}
	UART_Printf("Coast: r0=%d dps, %d deg in %u ms -> alpha=%d\r\n",
	            (int)coast_r0, (int)coast, (unsigned)(t_now - t_coast), (int)turn_alpha);
}

// One spin in place toward target (raw, unwrapped yaw value), in direction
// side (+1 / -1 = the way yaw must change): lift on, fan at a full 90 deg,
// thrust; lift + thrust cut when the yaw rate says the coast will end on
// the target; waits until the rotation has stopped (IMU).
// stuck_check: TURN mode only (the rotation-stuck check); off for the
// rotations of the cruise re-centre (cruise-stuck algorithm).
// Returns true if it got stuck (stopped).
static bool Spin(int8_t side, float target, bool stuck_check)
{
	phase = stuck_check ? "ROTATE" : "RC-ROT";     // RC-ROT: re-centre rotation
	float sgn = (float)side;
	// Small correction: less thrust, it would overshoot at full power.
	uint8_t pwm = (fabsf(target - imu.yaw_deg) < TURN_FINE_DEG)
	              ? TURN_FINE_PWM : THRUST_TURN_PWM;

	// Lift on, fan swung to a full 90 deg; thrust once the skirt is up and
	// the servo got there.
	Lift_Set(true);
	Thrust(0);
	float beam = (float)(side * fan_sign) * TURN_BEAM_DEG;
	uint32_t wait = SERVO_MIN_SETTLE_MS + (uint32_t)(fabsf(beam - beam_cmd) * SERVO_MS_PER_DEG);
	if (wait < RELIFT_MS) wait = RELIFT_MS;
	Beam_Set(beam, 90.0f);
	Wait_Ms(wait);

	float rem0 = sgn * (target - imu.yaw_deg);
	UART_Printf("Spin %d: %d deg to go\r\n", (int)side, (int)rem0);
	float rem_ref = rem0;                   // wrong-way check reference
	uint8_t flips = 0;
	uint32_t t0 = t_now, t_stall = t_now + TURN_SPINUP_MS;
	float yaw_stall = imu.yaw_deg;

	while (Tick()) {
		float rem = sgn * (target - imu.yaw_deg);            // deg still to turn
		float r = sgn * imu.rate_dps;                         // + = toward the target

		// Clearly turning the wrong way under thrust (not a wobble from the
		// lift fan starting): the fan must be on the other side (kept for
		// the next rotations). Checked again after a flip.
		if (flips < 2U && rem > rem_ref + TURN_WRONG_DEG && r < -TURN_WRONG_DPS) {
			flips++;
			fan_sign = (int8_t)-fan_sign;
			beam = -beam;
			rem_ref = rem;
			UART_Printf("Wrong way: fan side flipped (%d)\r\n", (int)fan_sign);
		}
		// Cut when the coast will carry it to the target.
		if (rem <= TURN_DONE_DEG || rem <= Spin_Lead(r, sgn * yaw_acc, rem0)) break;
		if ((uint32_t)(t_now - t0) > TURN_TIMEOUT_MS) {
			UART_Puts("Rotate timeout\r\n");
			break;
		}

		// Stuck: the yaw advanced less than TURN_STALL_DEG TOWARD THE TARGET
		// in the last TURN_STALL_MS under thrust (no move, or a move the
		// wrong way) -> stop; Rotate_To gets off the wall and goes on toward
		// the target. Not during the fan spin-up.
		if ((int32_t)(t_now - t_stall) < 0) {
			yaw_stall = imu.yaw_deg;        // first window starts after the spin-up
		} else if (stuck_check && (uint32_t)(t_now - t_stall) >= TURN_STALL_MS) {
			float moved = sgn * (imu.yaw_deg - yaw_stall);   // + = toward the target
			if (moved < TURN_STALL_DEG) {
				UART_Printf("STUCK while rotating (%d deg in %u ms): %d deg to go\r\n",
				            (int)moved, (unsigned)TURN_STALL_MS, (int)rem);
				Thrust(0);
				Lift_Set(false);
				Wait_Still(false, 0.0f, 0U);
				return true;
			}
			t_stall = t_now;
			yaw_stall = imu.yaw_deg;
		}
		Beam_Set(beam, 90.0f);
		Thrust(pwm);
	}

	// Cut lift + thrust: the skirt friction stops the rotation on the target.
	float r_cut = sgn * imu.rate_dps;
	UART_Printf("Cut: %d deg to go, r=%d, acc=%d, lead=%d\r\n",
	            (int)(sgn * (target - imu.yaw_deg)), (int)r_cut, (int)(sgn * yaw_acc),
	            (int)Spin_Lead(r_cut, sgn * yaw_acc, rem0));
	Thrust(0);
	Lift_Set(false);
	if (TURN_USE_RATE) Coast_Start();       // learn turn_alpha (rate mode only)
	// Rotation really over (IMU still) before the error is checked or
	// anything else starts. The US looks sideways here: IMU only.
	Wait_Still(false, 0.0f, 0U);
	return false;
}

// After a hit while rotating: drive straight ahead (current nose) a little
// to get off the wall, then stop. Skipped if the way ahead is blocked.
static void Rot_Escape(void)
{
	phase = "ESCAPE";
	float h = imu.yaw_deg;
	axis_hdg = h;
	Look_Start(0.0f, CRUISE_MAX_BEAM_DEG, t_now);
	Look_Wait();
	float d0 = US_ReadCm();
	if (d0 >= US_NONE_CM || d0 <= ROT_ESC_MIN_CM + 5.0f) {
		UART_Printf("Escape: ahead %d cm, no room\r\n", (d0 >= US_NONE_CM) ? -1 : (int)d0);
		return;
	}
	float stop = d0 - ROT_ESC_CM;
	if (stop < ROT_ESC_MIN_CM) stop = ROT_ESC_MIN_CM;
	UART_Printf("Escape: ahead %d cm, forward to %d\r\n", (int)d0, (int)stop);
	Lift_Set(true);
	Speed_Reset();
	uint32_t t0 = t_now;
	while (Tick()) {
		uint32_t in = t_now - t0;
		Beam_Set(Steer(h, h), CRUISE_MAX_BEAM_DEG);
		Thrust((in >= RELIFT_MS) ? ROT_ESC_PWM : 0U);
		if (in > RELIFT_MS + ROT_ESC_MAX_MS) break;
		if (!us_new || !fwd_ok) continue;
		Speed_Add(fwd, t_now);
		float v_trust = (sp_n >= 3U) ? v_close : 0.0f;
		if (fwd - Slide_Cm(v_trust) <= stop) break;
	}
	Brake(h, "escape", false);
}

// Rotates in place to the ABSOLUTE target angle: yaw is integrated from
// the one calibration at the start (never reset), headings are that start
// direction + n * 90 deg, so target - yaw is the rotation still to do (raw,
// no +-180 wrap: an over-turn is seen as one). Spin, coast, check, correct
// (either way) until within TURN_OK_DEG - nothing else meanwhile.
// turn_mode: a TURN (90 deg turn, spin back after an over-turn) -> the
// rotation-stuck check is on. false: re-centre rotation (CRUISE), no check.
static void Rotate_To(float target, bool turn_mode)
{
	float yaw0 = imu.yaw_deg;
	float dir = (target - yaw0 >= 0.0f) ? 1.0f : -1.0f;      // way of the turn
	for (uint8_t k = 0; k < TURN_MAX_SPINS && !run_over; k++) {
		float err = target - imu.yaw_deg;                    // still to rotate
		if (fabsf(err) <= TURN_OK_DEG) break;
		// Over-turn: never spun back here (the caller decides: small ->
		// CRUISE steering takes it out, big -> look ahead).
		if (k > 0 && dir * err < 0.0f) {
			UART_Printf("Over-turn %d deg\r\n", (int)(-dir * err));
			break;
		}
		if (k > 0) UART_Printf("Correction: yaw %d, target %d, %d to go\r\n",
		                       (int)imu.yaw_deg, (int)target, (int)err);
		if (Spin((err > 0.0f) ? 1 : -1, target, turn_mode)) {
			// Stuck. Little done yet: get off the wall and keep rotating.
			// Most of it done: stop here, the CRUISE steering takes the
			// heading (still the target angle) the rest of the way.
			float done = dir * (imu.yaw_deg - yaw0);
			if (done >= ROT_STUCK_CRUISE_DEG) {
				UART_Printf("Stuck after %d deg: cruise steers the rest\r\n", (int)done);
				break;
			}
			Rot_Escape();                   // off the wall, then on toward the target
		}
	}
	UART_Printf("Rotated %d deg: yaw %d -> %d (target %d)\r\n", (int)(imu.yaw_deg - yaw0),
	            (int)yaw0, (int)imu.yaw_deg, (int)target);
	Wait_Ms(ROT_END_DELAY_MS);              // rotation surely over before anything else
}

// Rotates 90 deg toward side (+1 / -1) from heading hdg (absolute, same
// frame as the yaw). The new heading is ALWAYS the target IMU angle
// hdg + side * 90 (the rotation error does not add up; CRUISE steers onto
// it). *turned = how far it really rotated from hdg toward side (IMU).
static float Rotate90(int8_t side, float hdg, float *turned)
{
	float target = hdg + (float)side * 90.0f;
	Rotate_To(target, true);
	*turned = (float)side * (imu.yaw_deg - hdg);
	return target;
}

// Distance (cm) ahead along heading hdg, craft resting (lift off).
// US_NONE_CM when nothing is in range (open).
static float Look_Ahead(float hdg)
{
	phase = "LOOK";
	axis_hdg = hdg;
	Look_Start(AngleDiff(hdg, imu.yaw_deg), CRUISE_MAX_BEAM_DEG, t_now);
	Look_Wait();
	float d = US_ReadCm();
	if (d < US_NONE_CM) d *= cosf(AngleDiff(imu.yaw_deg + beam_cmd, hdg) * DEG2RAD);
	return d;
}

/* ============================================================
   RE-CENTRING (stalled in the lane)
   ============================================================ */
// Stop, sweep the US over every fan angle, go toward the direction with the
// longest valid clear distance, then back onto hdg. The caller then starts
// the cruise again.
static void Recentre(float hdg)
{
	phase = "RECENTRE";
	Lift_Set(false);
	Thrust(0);
	Wait_Still(false, 0.0f, 0U);

	// Sweep from the side the fan is already on (shorter swing).
	float step = (beam_cmd >= 0.0f) ? -REPOS_SWEEP_STEP_DEG : REPOS_SWEEP_STEP_DEG;
	float b = (beam_cmd >= 0.0f) ? REPOS_SWEEP_MAX_DEG : -REPOS_SWEEP_MAX_DEG;
	// Ranked by the progress it gives along the lane: distance * cos(angle
	// from the heading), so near-heading ways win and a long, often bogus
	// diagonal echo counts less.
	float best_d = 0.0f, best_dir = 0.0f, best_score = 0.0f;
	uint8_t n = (uint8_t)(2.0f * REPOS_SWEEP_MAX_DEG / REPOS_SWEEP_STEP_DEG + 0.5f) + 1U;
	for (uint8_t i = 0; i < n && !run_over; i++, b += step) {
		Look_Start(b, 90.0f, t_now);
		Look_Wait();
		float d = US_ReadCm();
		float dir = imu.yaw_deg + beam_cmd;             // absolute direction looked at
		bool valid = d < US_NONE_CM && d >= REPOS_VALID_MIN_CM;
		float score = valid ? d * cosf(AngleDiff(dir, hdg) * DEG2RAD) : 0.0f;
		UART_Printf("  %d deg: %d cm (score %d)\r\n", (int)AngleDiff(dir, hdg),
		            valid ? (int)d : -1, (int)score);
		if (score > best_score) { best_score = score; best_d = d; best_dir = dir; }
	}
	if (run_over) return;
	if (best_d <= REPOS_GAP_CM + 5.0f) {
		UART_Puts("Re-centre: no clear way\r\n");
		return;
	}
	float stop_cm = best_d - REPOS_MOVE_CM;
	if (stop_cm < REPOS_GAP_CM) stop_cm = REPOS_GAP_CM;
	UART_Printf("Re-centre: best %d deg (%d cm, score %d), drive to %d cm\r\n",
	            (int)AngleDiff(best_dir, hdg), (int)best_d, (int)best_score, (int)stop_cm);

	// Nose toward it (the cruise steering only reaches CRUISE_MAX_BEAM_DEG).
	if (fabsf(AngleDiff(best_dir, imu.yaw_deg)) > CRUISE_MAX_BEAM_DEG)
		Rotate_To(imu.yaw_deg + AngleDiff(best_dir, imu.yaw_deg), false);
	if (run_over) return;
	phase = "RECENTRE";

	float rhdg = best_dir;
	axis_hdg = rhdg;
	Lift_Set(true);
	Look_Start(AngleDiff(rhdg, imu.yaw_deg), CRUISE_MAX_BEAM_DEG, t_now);
	Speed_Reset();
	hull_fix = false;
	float pwm = CREEP_PWM_START;
	bool fresh = false;
	uint32_t t0 = t_now;
	while (Tick()) {
		Beam_Set(Steer(rhdg, rhdg), CRUISE_MAX_BEAM_DEG);
		Thrust(((uint32_t)(t_now - t0) >= RELIFT_MS) ? (uint8_t)pwm : 0U);
		if ((uint32_t)(t_now - t0) > REPOS_MAX_MS) {
			UART_Puts("Re-centre: timeout\r\n");
			break;
		}
		if (!fresh) { fresh = Look_Done(t_now); continue; }
		if (!us_new || !fwd_ok) continue;
		Speed_Add(fwd, t_now);
		if (thrust != 0U) pwm = Drive_Speed(pwm, REPOS_V_MPS);
		float v_trust = (sp_n >= 3U) ? v_close : 0.0f;
		if (fwd < US_NONE_CM && fwd - Slide_Cm(v_trust) <= stop_cm) {
			UART_Printf("Re-centred: %d cm\r\n", (int)fwd);
			break;
		}
	}
	Brake(rhdg, "re-centre", false);
	if (run_over) return;
	// Back onto the lane heading before the cruise restarts.
	if (fabsf(AngleDiff(hdg, imu.yaw_deg)) > CRUISE_ALIGN_DEG) Rotate_To(hdg, false);
	axis_hdg = hdg;
}

/* ============================================================
   CRUISE to the next wall
   ============================================================ */
// Drives along hdg and stops US_CRUISE_STOP_CM from the wall ahead.
// Returns true when stopped at the wall, false when the run time is over.
static bool Cruise(float hdg)
{
	axis_hdg = hdg;
	uint8_t tries = 0, repos_n = 0;

	for (;;) {                              // (re)start: first, after creep / re-centre
		bool creep = (tries > 0);
		phase = creep ? "CREEP" : "CRUISE";
		Lift_Set(true);
		Look_Start(AngleDiff(hdg, imu.yaw_deg), CRUISE_MAX_BEAM_DEG, t_now);
		Speed_Reset();
		Lat_Reset();
		hull_fix = false;
		near_wall = false;
		impact_n = 0;
		bool fresh = false, aligned = false, restart = false;
		float pwm = CREEP_PWM_START;
		uint32_t t0 = t_now, t_slow = 0;

		while (!restart) {
			if (!Tick()) return false;
			uint32_t in = t_now - t0;
			float off = (!creep && in > LAT_SETTLE_MS) ? Lat_Offset() : 0.0f;
			Beam_Set(Steer(hdg + off, hdg), CRUISE_MAX_BEAM_DEG);
			Thrust((in < RELIFT_MS) ? 0U : (creep ? (uint8_t)pwm : THRUST_CRUISE_PWM));
			if (!fresh) fresh = Look_Done(t_now);

			if (!aligned) {
				// Line up with the heading first: until then the US may see
				// a side wall (no stop / impact / stall decisions).
				float hull = AngleDiff(imu.yaw_deg, hdg);
				if (fabsf(hull) < CRUISE_ALIGN_DEG || in > CRUISE_ALIGN_MAX_MS) {
					aligned = true;
					fresh = false;          // fresh pings from the lined-up beam
					Look_Start(beam_cmd, CRUISE_MAX_BEAM_DEG, t_now);
				}
				continue;
			}
			if (Impact_Check()) {
				UART_Printf("IMPACT afwd=%d\r\n", (int)(imu.a_fwd_g * 100.0f));
				Brake(hdg, "impact", true);
				return !run_over;
			}
			if (creep && in > CREEP_MAX_MS) {
				Brake(hdg, "creep timeout", false);
				return !run_over;
			}
			if (!fresh || !us_new) continue;
			if (!fwd_ok) { Speed_Reset(); continue; }
			near_wall = fwd < IMPACT_NEAR_CM;
			Speed_Add(fwd, t_now);
			if (creep && thrust != 0U) pwm = Drive_Speed(pwm, CREEP_V_MPS);

			// Wall: cut early by the predicted slide, so it STOPS at the distance.
			// The speed is only trusted from 3 readings: 2 readings 60 ms
			// apart gave a false 0.49 m/s right after the line-up.
			float v_trust = (sp_n >= 3U) ? v_close : 0.0f;
			float slide = CRUISE_USE_SPEED ? Slide_Cm(v_trust) : CRUISE_FIXED_SLIDE_CM;
			if (fwd < US_NONE_CM && fwd - slide <= US_CRUISE_STOP_CM) {
				float d = Brake(hdg, creep ? "creep" : "wall", false);
				if (run_over) return false;
				if (d < US_NONE_CM && d > US_CRUISE_STOP_CM + STOP_TOL_CM && tries < MAX_TRIES) {
					tries++;                // stopped short: creep the rest
					restart = true;
					continue;
				}
				return true;
			}
#if REPOS_ENABLE
			// Stalled (full thrust, hardly closing on the wall): re-centre.
			// Only while not accelerating (|accel| under the threshold, or
			// slowing): a craft still picking up speed is not stalled.
			// Out-of-range readings take no part in the decision (neither
			// count toward a stall nor reset it).
			bool not_accel = fabsf(acc_fwd) < REPOS_ACC_G || acc_fwd < 0.0f;
			if (fwd >= US_NONE_CM) {
				// ignored
			} else if (!creep && in > REPOS_AFTER_MS && sp_n >= 3U &&
			    fwd > REPOS_MIN_FWD_CM && v_close < REPOS_V_STALL_MPS && not_accel &&
			    repos_n < REPOS_MAX_PER_CRUISE) {
				if (t_slow == 0) t_slow = t_now;
				else if ((uint32_t)(t_now - t_slow) >= REPOS_HOLD_MS) {
					repos_n++;
					UART_Printf("Stalled (v=%d) at d=%d: re-centre\r\n",
					            (int)(v_close * 100.0f), (int)fwd);
					Recentre(hdg);
					if (run_over) return false;
					restart = true;
				}
			} else {
				t_slow = 0;
			}
#endif
		}
	}
}

/* ============================================================
   START / END
   ============================================================ */
// Skirt inflates; the hover tilt differs from the floor tilt, so the
// accelerometer zero is measured again while hovering.
static void Spool(void)
{
	phase = "SPOOL";
	Lift_Set(true);
	Thrust(0);
	float sl = 0.0f, sf = 0.0f;
	uint16_t n = 0;
	uint32_t t0 = t_now;
	while (Tick() && (uint32_t)(t_now - t0) < LIFT_SPOOL_MS) {
		Beam_Set(AngleDiff(0.0f, imu.yaw_deg), CRUISE_MAX_BEAM_DEG);
		if ((uint32_t)(t_now - t0) >= LIFT_SPOOL_MS - HOVER_ZERO_MS) {
			sl += imu.a_lat_g; sf += imu.a_fwd_g; n++;
		}
	}
	if (n > 0U) {
		acc_bias_lat += (float)ACC_LAT_SIGN * (sl / (float)n) * ACC_LSB_PER_G;
		acc_bias_fwd += (float)ACC_FWD_SIGN * (sf / (float)n) * ACC_LSB_PER_G;
	}
}

static void Finish(const char *why)
{
	phase = "DONE";
	Lift_Set(false);
	Thrust(0);
	Beam_Set(0.0f, 90.0f);
	PORTB |= (1 << FINISH_LED);
	UART_Printf("FINISHED (%s) in %u.%u s, %u rotations\r\n", why,
	            (unsigned)((t_now - t_run) / 1000U), (unsigned)(((t_now - t_run) / 100U) % 10U),
	            (unsigned)n_rot);
	while (1) Tick();                       // telemetry keeps going
}

/* ============================================================
   MAIN
   ============================================================ */
int main(void)
{
	cli();
	DDRB |= (1 << FINISH_LED);
	PORTB &= ~(1 << FINISH_LED);
	UART_Init();
	DDRD |= (1 << LIFT_FAN_PIN);
	Lift_Set(false);
	Thrust_Init();
	Servo_Init();
	US_Init();                              // also the 1 ms time base
	sei();

	Thrust_Set(0);
	Beam_Set(0.0f, 90.0f);
	UART_Puts("\r\nENGR290 T11 TRACK RUN B\r\n");
	_delay_ms(START_DELAY_MS);

	if (!IMU_Init()) {
		UART_Puts("MPU-6050 NOT FOUND - halted\r\n");
		while (1) {}
	}
	UART_Puts("Calibrating, keep still...\r\n");
	if (!IMU_Calibrate()) {
		UART_Puts("Calibration failed - halted\r\n");
		while (1) {}
	}
	UART_Puts("Go\r\n");

	t_loop = millis();
	t_tel = t_run = t_now = t_loop;
	us_seen = US_Results();

#if APP_MODE == 1
	// Bench: fans off, beam held on heading 0 (with the drift correction).
	phase = "BENCH";
	(void)Spool; (void)Finish; (void)Cruise; (void)Scan; (void)Rotate90; (void)Look_Ahead;
	while (1) {
		Tick();
		Beam_Set(Steer(Lat_Offset(), 0.0f), CRUISE_MAX_BEAM_DEG);
		static uint32_t t_b = 0;
		if ((uint32_t)(t_now - t_b) >= 200U) {
			t_b = t_now;
			UART_Printf("alat=%d afwd=%d vl=%d yl=%d us=%d\r\n",
			            (int)(imu.a_lat_g * 100.0f), (int)(imu.a_fwd_g * 100.0f),
			            (int)(imu.v_lat_mps * 100.0f), (int)(imu.y_lat_m * 100.0f),
			            (int)US_ReadCm());
		}
	}
#else
	Spool();
	float hdg = 0.0f;                       // heading being driven (yaw 0 = start)
	float lane_hdg = 0.0f;                  // heading of the current lane
	uint8_t n_uturns = 0;
	const char *why = "run time";
	int8_t forced = 0;                      // != 0: next turn that way, no cruise / scan
	while (!run_over) {
		if (forced == 0 && !Cruise(hdg)) break;     // stopped US_CRUISE_STOP_CM from a wall

		// U-turn progress, from the headings the IMU rotations gave:
		// ~0 = in a lane (lane end), ~+-90 = crossing (half of the U-turn).
		float progress = AngleDiff(hdg, lane_hdg);
		bool lane_end = fabsf(progress) < 45.0f;
		if (lane_end && n_uturns >= TOTAL_UTURNS) { why = "all U-turns done"; break; }
		// Lane end: no preference, the most free way. Crossing end (90 of
		// the U-turn done): the other 90 the SAME way completes the 180,
		// unless the scan sees that side blocked.
		int8_t side;
		if (forced != 0) {
			side = forced;                  // over-turned onto a close wall
			forced = 0;
			UART_Printf("Second 90 to %d right away\r\n", (int)side);
		} else {
			int8_t expect = lane_end ? 0 : ((progress > 0.0f) ? 1 : -1);
			side = Scan(hdg, expect);
			if (run_over) break;
			if (side == 0) { why = "no free way"; break; }
			if (lane_end) UART_Printf("Lane end: first 90 to %d\r\n", (int)side);
			else          UART_Printf("Crossing end: second 90 to %d (U-turn at %d)\r\n",
			                          (int)side, (int)progress);
		}
		float turned;
		hdg = Rotate90(side, hdg, &turned);
		n_rot++;
		if (turned > TURN_CRUISE_MAX_DEG) {
			// Turned too far for the cruise steering: wall close ahead ->
			// straight into the second turn (same way); else spin back to
			// the target heading, then cruise.
			float d = Look_Ahead(hdg);
			if (run_over) break;
			if (d < US_CRUISE_STOP_CM) forced = side;
			UART_Printf("Over-turn (%d deg), ahead %d cm: %S\r\n", (int)turned,
			            (d >= US_NONE_CM) ? -1 : (int)d,
			            forced ? PSTR("second turn") : PSTR("back to the heading"));
			if (!forced) Rotate_To(hdg, true);
		}
		if (fabsf(AngleDiff(hdg, lane_hdg)) > 135.0f) {
			// 180 from the old lane: in the new lane.
			lane_hdg = hdg;
			n_uturns++;
			UART_Printf("U-turn %u done\r\n", (unsigned)n_uturns);
		}
	}
	Finish(why);
#endif
	return 0;
}
