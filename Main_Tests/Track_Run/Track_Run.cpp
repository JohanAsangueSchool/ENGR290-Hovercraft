/*
 * ENGR290 - Team 11 - TRACK RUN (complete the track, no bonus)
 *
 * Track: 4 straight lanes (235 cm long, 50-55 cm wide, 15 cm walls) joined
 * by 3 U-turns. Obstacles of 1-3 mm in lanes 2-4. The run ends at the end
 * of lane 4 (no bar stop, no exit: those are bonuses).
 *
 * Hardware (same wiring as Test_Manual)
 *   Lift fan   PD4 (on/off)          Thrust fan  PD6 / OC0A (PWM)
 *   Servo      PB1 / OC1A            HC-SR04     TRIG PB5, ECHO PD3 (INT1)
 *   MPU-6050   SDA PC4 / SCL PC5     Finish LED  PB3
 *   The thrust fan is on the servo and the US sensor is on the fan: the
 *   sensor always looks the way the fan points ("beam").
 *
 * Every step ends on a SENSOR condition (no fixed power delays). Times
 * below are only timeouts or physical minimums (servo travel, skirt).
 *
 *   SPOOL   lift on, accelerometer re-zeroed while hovering
 *   CRUISE  full thrust down the lane. The fan (and US beam) is held on
 *           the lane heading by the gyro; the craft hangs behind the fan
 *           and lines up by itself. Side drift (accelerometer, measured
 *           along the lane) tilts the fan slightly into the drift.
 *           Brake when  distance ahead - predicted slide <= END_STOP_CM.
 *   BRAKE   lift off + thrust off (skirt drags) until the IMU AND the US
 *           say the craft is still. The braking deceleration is learned.
 *   CREEP   stopped too far from the wall: slow, speed-controlled advance.
 *   SCAN    look left and right (craft resting). The side with an opening
 *           is the U-turn side. If no side is open, the craft is not at
 *           the end of the lane yet: creep on.
 *   ROT1    UTURN_CROSS 0 (default): fan held at a full 90 deg toward the
 *           opening until the gyro says 180 deg are done, then CRUISE.
 *           UTURN_CROSS 1: rotate 90 deg only, then CROSS and ROT2.
 *   CROSS   drive across into the next lane. The US now looks at the FAR
 *           wall of the next lane: stopping at CROSS_STOP_CM from it puts
 *           the craft in the CENTRE of the new lane (lateral position
 *           corrected with a real distance, not an estimate).
 *   ROT2    rotate the last 90 deg, then CRUISE down the new lane.
 *   Wall hit (did not stop in time: IMU jolt near the wall, or stopped
 *           against it): no creep, straight into the U-turn (side known)
 *           or brake + side scan first (first lane end).
 *   A U-turn, once started, is ONE continuous rotation: lift on, fan at a
 *   full 90 deg, never stopped or swung to look until 180 deg are done
 *   (a stop half way lets the craft drift and get stuck).
 *   DONE    after TOTAL_UTURNS turns, the next lane end stops the run.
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

/* ============================================================
   MODE
   0 = track run
   1 = bench test: fans OFF, the servo holds the beam on the start heading
       (with the side-drift correction), everything is printed. Use it to
       check the signs below before the first run.
   ============================================================ */
#define APP_MODE                0

/* ============================================================
   TRACK
   ============================================================ */
#define TOTAL_UTURNS            3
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
// Servo angle = BEAM_SERVO_SIGN * beam. Test_Manual held the fan on the
// heading with servo = yaw - heading (beam = heading - yaw) -> -1.
// Check: rotate the craft by hand, the fan must keep pointing the same way.
#define BEAM_SERVO_SIGN         (-1)
#define GYRO_Z_SIGN             1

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
#define CREEP_PWM_START         150.0f      // creep / cross: start value, then
#define CREEP_PWM_MIN           70.0f       // adjusted to hold the speed below
#define CREEP_PWM_STEP          8.0f        // per US reading (~60 ms)
#define CREEP_V_MPS             0.20f       // creep toward the end wall
#define CROSS_V_MPS             0.30f       // crossing into the next lane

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

/* ============================================================
   LATERAL DRIFT (accelerometer, along the lane axis)
   Speed: leaky integral of the side acceleration (tau LAT_V_TAU_S).
   Offset: leaky integral of that speed (tau LAT_Y_TAU_S).
   The fan is tilted into the drift by
       -(K_LAT_V * v_lat + K_LAT_Y * y_lat), clamped to LAT_MAX_DEG.
   Check (APP_MODE 1): slide the craft toward its + side without turning
   it: vl must go positive and the beam must move to the - side.
   Set K_LAT_V and K_LAT_Y to 0 to disable.
   ============================================================ */
#define K_LAT_V_DEG_PER_MPS     30.0f
#define K_LAT_Y_DEG_PER_M       20.0f
#define LAT_MAX_DEG             8.0f
#define LAT_V_TAU_S             1.5f
#define LAT_Y_TAU_S             4.0f
#define LAT_DEADBAND_G          0.03f
#define LAT_SETTLE_MS           500U        // ignored right after entering a lane

/* ============================================================
   ULTRASONIC DECISIONS (distance seen BY THE SENSOR, cm)
   ============================================================ */
#define US_BEAM_VALID_DEG       15.0f       // ignore the US when the beam is this far
                                            // off the axis (it would see a side wall)
#define US_FRESH_PINGS          4U          // new pings after a servo move (median of 3)

// End of lane
// END_STOP_CM is the REST distance: CRUISE cuts lift + thrust early, when
// distance - predicted slide (from the measured speed) <= END_STOP_CM, so
// the craft STOPS here. Set it to what the US reads with the craft in the
// middle of the turning lane.
#define END_STOP_CM             50.0f
#define END_TOL_CM              12.0f       // stopped farther than STOP + TOL: creep
#define CREEP_MAX_MS            5000U
#define MAX_TRIES               3U          // creep / re-cross attempts

// Side scan at the lane end
#define SIDE_OPEN_MIN_CM        45.0f       // a side reading more than this = opening
#define SIDE_DIFF_CM            15.0f       // closer readings: trust the left/right
                                            // alternation of the serpentine
#define TRUST_ALTERNATION       0           // 1: no scan after the first U-turn
                                            // (saves ~1.2 s per turn)

// Crossing into the next lane: distance to the far wall of the new lane
// when the craft is in its CENTRE. Measure it: craft centred in a lane,
// rotated 90 deg facing a wall, fan straight (Test_Rotate, SERVO_DEG 0).
#define CROSS_STOP_CM           40.0f
#define CROSS_TOL_CM            8.0f
#define CROSS_MAX_MS            4000U

// Braking (lift off): slide = v * BRAKE_LAG_S + v^2 / (2 * a), a learned
#define BRAKE_A_INIT            1.5f        // m/s^2
#define BRAKE_A_MIN             0.4f
#define BRAKE_A_MAX             5.0f
#define BRAKE_LAG_S             0.15f       // US delay (median) + skirt collapse
#define V_MAX_MPS               3.0f

// "Still" (end of a brake): IMU quiet AND US distance steady
#define STILL_RATE_DPS          5.0f
#define STILL_ACC_G             0.08f
#define STILL_US_CM             2.0f
#define STILL_HOLD_MS           200U
#define BRAKE_MIN_MS            300U
#define BRAKE_MAX_MS            3000U

/* ============================================================
   ROTATION (90 deg steps)
   ============================================================ */
// U-turn style:
//   0 = ONE rotation: fan held at a full TURN_BEAM_DEG (90 deg, max turning
//       torque) until the gyro says the craft has turned 180 deg; the arc
//       carries it into the next lane, then CRUISE.
//   1 = ROT1 90 deg, CROSS (US-measured to the centre of the next lane),
//       ROT2 90 deg.
#define UTURN_CROSS             0
#define TURN_BEAM_DEG           90.0f       // fan angle while rotating
#define TURN_DETECT_DEG         12.0f       // first turn: learn which way it rotates
#define TURN_HANDOFF_DEG        10.0f       // this close: hand over to the heading
                                            // hold (the craft lines up behind the fan)
// Early hand-over from the measured yaw rate r (gyro, toward the target):
//     lead = r * TURN_LAG_S + r^2 / (2 * turn_alpha)
// r * TURN_LAG_S: the fan keeps turning the craft while the servo swings
// back. r^2 / (2 alpha): coasting while the rotation is braked. turn_alpha
// is LEARNED after every U-turn from the gyro: how far the craft really
// rotated after the hand-over before its rotation stopped.
#define TURN_LAG_S              0.15f       // servo swing back + response
#define TURN_ALPHA_INIT_DPS2    400.0f      // first guess of the rotation braking
#define TURN_ALPHA_MIN_DPS2     100.0f
#define TURN_ALPHA_MAX_DPS2     3000.0f
#define TURN_LEAD_MAX_DEG       40.0f       // safety cap on the lead
#define COAST_STOP_DPS          10.0f       // rotation below this = coasting over
#define COAST_MAX_MS            2000U
#define COAST_MIN_RATE_DPS      40.0f       // learn only from a real spin
// After a U-turn, CRUISE only trusts the end-wall stop / impact / stall
// checks once the hull is within CRUISE_ALIGN_DEG of the lane (or after
// CRUISE_ALIGN_MAX_MS): before that the US may see a side wall.
#define CRUISE_ALIGN_DEG        20.0f
#define CRUISE_ALIGN_MAX_MS     2500U
#define TURN_TIMEOUT_MS         5000U
#define TURN_STALL_MS           700U        // heading moved less than TURN_STALL_DEG
#define TURN_STALL_DEG          4.0f        // in this time: stuck
#define TURN_PUSH_BEAM_DEG      45.0f       // unstick: less fan angle, more push

/* ============================================================
   WALL HIT RECOVERY
   The craft did not stop in time and hit the end wall (IMU jolt while
   close to the wall, or stopped much closer than END_STOP_CM). No creep:
   the U-turn starts right away (side known from the serpentine) or after
   the side scan (first lane end), as one continuous 180 deg rotation with
   the fan at a full 90 deg (also in UTURN_CROSS mode, which stops half way).
   ============================================================ */
#define IMPACT_ENABLE           1
#define IMPACT_G                0.60f       // |forward accel| jolt (g)
#define IMPACT_COUNT            2U          // consecutive IMU samples (10 ms apart)
#define IMPACT_NEAR_CM          90.0f       // only believed when the last US reading
                                            // said the wall was this close (the 1-3 mm
                                            // obstacle strips also jolt the craft)
#define WALL_TOO_CLOSE_CM       25.0f       // stopped closer than this = against the wall

/* ============================================================
   RE-CENTRING (craft stalled in the lane, e.g. rubbing a side wall)
   CRUISE, after REPOS_AFTER_MS: closing speed below REPOS_V_STALL_MPS
   for REPOS_HOLD_MS ->
     RSCAN   stop (lift off), measure both side walls
     RDRIVE  drive toward the side with the most room, heading
             REPOS_ANGLE_DEG off the lane, until the US (looking along that
             diagonal at the far wall) says the craft is at the lane centre:
                 beam distance * sin(angle) <= (left + right) / 2
             then back to CRUISE on the lane heading.
   ============================================================ */
#define REPOS_ENABLE            1
#define REPOS_AFTER_MS          2000U       // cruise time before the check starts
#define REPOS_V_STALL_MPS       0.10f       // speed below this = stalled
#define REPOS_HOLD_MS           600U        // ... for this long
#define REPOS_ANGLE_DEG         30.0f       // heading off the lane while re-centring
#define REPOS_V_MPS             0.25f       // speed while re-centring (PWM adjusted)
#define REPOS_MIN_OFF_CM        8.0f        // already this close to the centre: no move
#define REPOS_MIN_FWD_CM        120.0f      // only this far from the end wall (else the
                                            // diagonal beam would see the end wall)
#define REPOS_MAX_MS            3000U       // drive time limit
#define REPOS_MAX_PER_LANE      3U
#define IMPACT_BRAKE_FACTOR     0.7f        // hit during cruise: brake earlier next time
#define TURN_PUSH_MS            400U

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

// printf style, integers only (no %f on AVR).
static void UART_Printf(const char *fmt, ...)
{
	char b[100];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(b, sizeof(b), fmt, ap);
	va_end(ap);
	UART_Puts(b);
}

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

static volatile uint16_t us_echo[3] = { US_NONE, US_NONE, US_NONE };
static volatile uint8_t us_idx = 0;
static volatile uint8_t us_count = 0;       // +1 per ping result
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
	us_echo[us_idx] = w;
	us_idx = (uint8_t)((us_idx + 1U) % 3U);
	us_count++;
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

// Median of the last 3 pings (1 miss ignored), 999 = nothing in range.
static float US_ReadCm(void)
{
	uint16_t e[3], v[3];
	uint8_t n = 0;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { e[0] = us_echo[0]; e[1] = us_echo[1]; e[2] = us_echo[2]; }
	for (uint8_t i = 0; i < 3; i++)
		if (e[i] != US_NONE && e[i] / 58U <= 400U) v[n++] = e[i];
	uint16_t m;
	if (n < 2) return US_NONE_CM;
	if (n == 2) {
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
	if (!look_marked) { look_mark = US_Count(); look_marked = true; return false; }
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
   STATE MACHINE
   ============================================================ */
typedef enum {
	ST_SPOOL = 0, ST_CRUISE, ST_BRAKE, ST_CREEP, ST_SCAN,
	ST_ROT1, ST_CROSS, ST_ROT2,
	ST_RSCAN, ST_RDRIVE, ST_DONE
} state_t;

static const char *const ST_NAME[] = {
	"SPOOL", "CRUISE", "BRAKE", "CREEP", "SCAN", "ROT1", "CROSS", "ROT2",
	"RSCAN", "RDRIVE", "DONE"
};

typedef enum { BR_END = 0, BR_CROSS } brake_ctx_t;

static state_t st = ST_SPOOL;
static uint32_t t_state = 0;
static uint8_t turns = 0;               // U-turns completed
static float lane_hdg = 0.0f;           // heading of the current lane
static float cross_hdg = 0.0f;          // heading while crossing
static int8_t open_side = 0;            // side of the opening (+1 / -1, beam sign)
static int8_t last_side = 0;            // side of the previous U-turn
static int8_t turn_map = 0;             // yaw turns by turn_map * open_side (learned)
static uint8_t tries = 0;
static float drive_pwm = CREEP_PWM_START;
static bool fresh = false;              // US readings valid since the last servo move
static bool lat_on = false;
static uint8_t thrust = 0;
static float fwd = US_NONE_CM;
static bool fwd_ok = false;

// brake
static brake_ctx_t brake_ctx = BR_END;
static float brake_ref = 0.0f;
static float brake_d0 = US_NONE_CM, brake_v0 = 0.0f;
static uint32_t t_still = 0;
static float us_prev = -1.0f;
static uint8_t us_steady = 0;
// scan
static uint8_t scan_phase = 0;
static int8_t scan_side[2];
static float scan_d[2];
static uint8_t no_open = 0;             // scans in a row that found no opening
// rotation
static float rot_yaw0 = 0.0f, yaw_stall = 0.0f;
static float rot_off0 = 0.0f;           // hull angle off the lane when the turn started
static int8_t rot_sign = 0;             // way the craft actually rotates (+1 / -1)
static float turn_alpha = TURN_ALPHA_INIT_DPS2;     // learned rotation braking
// coast after the hand-over (to learn turn_alpha)
static bool coast_on = false;
static float coast_r0 = 0.0f, coast_yaw0 = 0.0f, coast_dir = 0.0f;
static uint32_t t_coast = 0;
static uint32_t t_thrust = 0, t_stall = 0, t_push_end = 0;
// wall hit
static bool wall_hit = false;           // this lane end: craft is against the wall
static bool cruise_aligned = false;     // CRUISE: hull lined up with the lane yet
static bool near_wall = false;          // last US reading ahead < IMPACT_NEAR_CM
static uint8_t impact_n = 0;
// re-centring
static uint32_t t_stall_v = 0;          // cruise speed below the stall limit since
static uint8_t repos_n = 0;             // re-centrings in this lane
static float repos_hdg = 0.0f;          // diagonal heading toward the centre
static float repos_beam_cm = 0.0f;      // stop when the diagonal US distance is below this
// spool
static float hz_lat = 0.0f, hz_fwd = 0.0f;
static uint16_t hz_n = 0;

static void Go(state_t s, uint32_t now)
{
	st = s;
	t_state = now;
}

static void Enter_Cruise(uint32_t now)
{
	Lift_Set(true);
	Look_Start(AngleDiff(lane_hdg, imu.yaw_deg), CRUISE_MAX_BEAM_DEG, now);
	Speed_Reset();
	Lat_Reset();
	hull_fix = false;
	fresh = false;
	cruise_aligned = false;
	tries = 0;
	Go(ST_CRUISE, now);
	UART_Printf("Lane %u\r\n", (unsigned)(turns + 1U));
}

static void Enter_Brake(brake_ctx_t ctx, float ref, uint32_t now, const char *why)
{
	Lift_Set(false);
	thrust = 0;
	brake_ctx = ctx;
	brake_ref = ref;
	brake_d0 = (fwd_ok && fresh) ? fwd : US_NONE_CM;
	brake_v0 = v_close;
	t_still = 0;
	us_prev = -1.0f;
	us_steady = 0;
	Go(ST_BRAKE, now);
	UART_Printf("Brake (%s) d=%d v=%d slide=%d a=%d\r\n", why, (int)fwd,
	            (int)(v_close * 100.0f), (int)Slide_Cm(v_close), (int)(brake_a * 100.0f));
}

static void Enter_Drive(state_t s, float hdg, float pwm, uint32_t now)
{
	Lift_Set(true);
	t_thrust = now + RELIFT_MS;
	drive_pwm = pwm;
	Look_Start(AngleDiff(hdg, imu.yaw_deg), CRUISE_MAX_BEAM_DEG, now);
	Speed_Reset();
	hull_fix = false;
	fresh = false;
	Go(s, now);
}

static void Scan_Look(uint8_t i, uint32_t now)
{
	// Perpendicular to the lane walls, whatever the hull angle.
	Look_Start((float)scan_side[i] * 90.0f + AngleDiff(lane_hdg, imu.yaw_deg), 90.0f, now);
}

static void Enter_Rot(state_t s, uint32_t now)
{
	Lift_Set(true);
	float travel = fabsf((float)open_side * TURN_BEAM_DEG - beam_cmd);
	Beam_Set((float)open_side * TURN_BEAM_DEG, 90.0f);
	uint32_t wait = SERVO_MIN_SETTLE_MS + (uint32_t)(travel * SERVO_MS_PER_DEG);
	if (wait < RELIFT_MS) wait = RELIFT_MS;
	t_thrust = now + wait;
	t_stall = 0;
	t_push_end = 0;
	rot_yaw0 = imu.yaw_deg;
	rot_off0 = AngleDiff(imu.yaw_deg, lane_hdg);   // hull already off the lane axis
	rot_sign = 0;
	Go(s, now);
}

// Stalled in the lane: stop and measure both side walls (RSCAN).
static void Enter_Repos_Scan(uint32_t now)
{
	Lift_Set(false);                        // rest on the floor: no drift while looking
	thrust = 0;
	t_stall_v = 0;
	scan_side[0] = -1;
	scan_side[1] = 1;
	scan_phase = 0;
	Scan_Look(0, now);
	Go(ST_RSCAN, now);
}

// Start the U-turn. Always one continuous rotation once started (after a
// wall hit too): no stop, no servo look until it is done.
static void Enter_UTurn(uint32_t now)
{
	if (wall_hit) UART_Printf("Wall hit: continuous U-turn to %d\r\n", (int)open_side);
	Enter_Rot(ST_ROT1, now);
}

// IMU jolt while the wall ahead is close = the craft hit the end wall.
// Call every loop while driving toward the end wall.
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

static void Enter_Scan(uint32_t now)
{
	Lift_Set(false);
	thrust = 0;
	tries = 0;
#if TRUST_ALTERNATION
	if (last_side != 0) {
		open_side = (int8_t)-last_side;
		UART_Printf("U-turn to %d (alternation)\r\n", (int)open_side);
		Enter_UTurn(now);
		return;
	}
#endif
	// Look at the side expected to be closed first, so the fan ends up on
	// the opening side, ready to turn.
	int8_t expect = (last_side != 0) ? (int8_t)-last_side : (int8_t)-1;
	scan_side[0] = (int8_t)-expect;
	scan_side[1] = expect;
	scan_phase = 0;
	Scan_Look(0, now);
	Go(ST_SCAN, now);
}

// Angle (deg) the craft will still rotate after the hand-over, from the
// measured yaw rate r toward the target (deg/s). Rotating away: 0.
static float Turn_Lead(float r)
{
	if (r <= 0.0f) return 0.0f;
	float lead = r * TURN_LAG_S + r * r / (2.0f * turn_alpha);
	return (lead > TURN_LEAD_MAX_DEG) ? TURN_LEAD_MAX_DEG : lead;
}

// Hand-over: start watching the coast to learn turn_alpha.
static void Coast_Start(uint32_t now)
{
	coast_r0 = fabsf(imu.rate_dps);
	coast_dir = (imu.rate_dps >= 0.0f) ? 1.0f : -1.0f;
	coast_yaw0 = imu.yaw_deg;
	t_coast = now;
	coast_on = (coast_r0 >= COAST_MIN_RATE_DPS);
}

// Every loop: once the rotation has stopped, the angle covered since the
// hand-over gives the real braking: overshoot = r0 * lag + r0^2 / (2 alpha).
static void Coast_Update(uint32_t now)
{
	if (!coast_on) return;
	bool stopped = coast_dir * imu.rate_dps <= COAST_STOP_DPS;
	if (!stopped && (uint32_t)(now - t_coast) < COAST_MAX_MS) return;
	coast_on = false;
	float coast = coast_dir * (imu.yaw_deg - coast_yaw0);
	float brake_part = coast - coast_r0 * TURN_LAG_S;
	if (stopped && brake_part > 2.0f) {
		float a = coast_r0 * coast_r0 / (2.0f * brake_part);
		if (a < TURN_ALPHA_MIN_DPS2) a = TURN_ALPHA_MIN_DPS2;
		if (a > TURN_ALPHA_MAX_DPS2) a = TURN_ALPHA_MAX_DPS2;
		turn_alpha = 0.5f * turn_alpha + 0.5f * a;
	} else if (stopped) {
		// Stopped within the lag part: braking stronger than assumed.
		turn_alpha *= 1.5f;
		if (turn_alpha > TURN_ALPHA_MAX_DPS2) turn_alpha = TURN_ALPHA_MAX_DPS2;
	}
	UART_Printf("Coast: r0=%d dps, %d deg in %u ms -> alpha=%d\r\n",
	            (int)coast_r0, (int)coast, (unsigned)(now - t_coast), (int)turn_alpha);
}

// Rotation tick, shared by ROT1 and ROT2. Fan at a full
// TURN_BEAM_DEG on the open side. target_from_lane: rotation (deg) from the
// lane heading at which it ends (minus the hand-over lead).
// any_dir: count the rotation whichever way the craft really turns, else
// in the direction learned on the first turn (turn_map).
// Returns true when the hand-over angle is reached.
static bool Rotate_Tick(float target_from_lane, bool any_dir, uint32_t now)
{
	float beam = (float)open_side * TURN_BEAM_DEG;
	thrust = ((int32_t)(now - t_thrust) >= 0) ? THRUST_TURN_PWM : 0U;
	if (thrust != 0U && t_stall == 0) { t_stall = now; yaw_stall = imu.yaw_deg; }

	// First rotation: learn which way the craft turns for this fan side.
	if (turn_map == 0 && fabsf(imu.yaw_deg - rot_yaw0) >= TURN_DETECT_DEG) {
		int8_t sgn = (imu.yaw_deg > rot_yaw0) ? 1 : -1;
		turn_map = (int8_t)(sgn * open_side);
		UART_Printf("Turn map %d\r\n", (int)turn_map);
	}

	bool done = false;
	if (any_dir) {
		// The rotation does not always mirror the previous turn (lift fan
		// torque, skirt, wall contact); expecting the mirrored direction made
		// the "remaining" angle grow and the craft spin on to the timeout.
		// 180 deg either way faces down the same lane.
		float turned = (imu.yaw_deg - rot_yaw0) + rot_off0;
		rot_sign = (turned >= 0.0f) ? 1 : -1;
		float lead = Turn_Lead((float)rot_sign * imu.rate_dps);
		float early = (lead > TURN_HANDOFF_DEG) ? lead : TURN_HANDOFF_DEG;
		if (fabsf(turned) >= target_from_lane - early) done = true;
	} else if (turn_map != 0) {
		float sgn = (float)(turn_map * open_side);
		float target = lane_hdg + sgn * target_from_lane;
		float rem = sgn * (target - imu.yaw_deg);
		float lead = Turn_Lead(sgn * imu.rate_dps);
		if (rem <= TURN_HANDOFF_DEG || rem <= lead) done = true;
	}

	// Stall: heading not moving -> push with a smaller fan angle.
	if (t_push_end != 0) {
		if ((int32_t)(now - t_push_end) >= 0) {
			t_push_end = 0;
			t_stall = now;
			yaw_stall = imu.yaw_deg;
		} else {
			beam = (float)open_side * TURN_PUSH_BEAM_DEG;
		}
	} else if (t_stall != 0 && (uint32_t)(now - t_stall) >= TURN_STALL_MS) {
		if (!done && fabsf(imu.yaw_deg - yaw_stall) < TURN_STALL_DEG) {
			t_push_end = now + TURN_PUSH_MS;
			UART_Puts("Stall: push\r\n");
		}
		t_stall = now;
		yaw_stall = imu.yaw_deg;
	}
	Beam_Set(beam, 90.0f);

	if (!done && (uint32_t)(now - t_state) > TURN_TIMEOUT_MS) {
		UART_Puts("Turn timeout\r\n");
		if (turn_map == 0) turn_map = 1;        // no rotation seen: best guess
		done = true;
	}
	return done;
}

// Brake finished: decide what comes next.
static void Brake_Done(uint32_t now)
{
	bool far_known = fwd_ok && fwd < US_NONE_CM;

	if (brake_ctx == BR_END) {
		// Learn the braking deceleration from this slide.
		if (far_known && brake_d0 < US_NONE_CM && brake_v0 > 0.3f) {
			float slide_m = (brake_d0 - fwd) * 0.01f - brake_v0 * BRAKE_LAG_S;
			if (slide_m > 0.02f) {
				float a = brake_v0 * brake_v0 / (2.0f * slide_m);
				if (a < BRAKE_A_MIN) a = BRAKE_A_MIN;
				if (a > BRAKE_A_MAX) a = BRAKE_A_MAX;
				brake_a = 0.5f * brake_a + 0.5f * a;
			}
		}
		UART_Printf("Stopped d=%d\r\n", (int)fwd);
		// Backup of the IMU jolt: stopped right at the wall, or the US lost
		// the wall (too close to echo) after braking close to it.
		if ((far_known && fwd < WALL_TOO_CLOSE_CM) ||
		    (fwd_ok && fwd >= US_NONE_CM && brake_d0 < IMPACT_NEAR_CM)) {
			if (!wall_hit) UART_Puts("Against the wall\r\n");
			wall_hit = true;
		}
		if (!wall_hit && far_known && fwd > END_STOP_CM + END_TOL_CM && tries < MAX_TRIES) {
			tries++;
			Enter_Drive(ST_CREEP, lane_hdg, CREEP_PWM_START, now);
		} else if (turns >= TOTAL_UTURNS) {
			Go(ST_DONE, now);
			UART_Printf("FINISHED in %u.%u s\r\n", (unsigned)(now / 1000U), (unsigned)((now / 100U) % 10U));
		} else {
			Enter_Scan(now);
		}
	} else {
		UART_Printf("Crossed d=%d\r\n", (int)fwd);
		if (far_known && fwd > CROSS_STOP_CM + CROSS_TOL_CM && tries < MAX_TRIES) {
			tries++;
			Enter_Drive(ST_CROSS, cross_hdg, CREEP_PWM_START, now);
		} else {
			tries = 0;
			Enter_Rot(ST_ROT2, now);
		}
	}
}

// U-turn complete: the new lane heading is the old one + sign * 180 deg,
// sign = the way the craft rotated (so the yaw and the heading stay close).
static void Finish_UTurn(int8_t sign, uint32_t now)
{
	lane_hdg += (float)sign * 180.0f;
	turns++;
	last_side = open_side;
	wall_hit = false;
	near_wall = false;
	repos_n = 0;
	Enter_Cruise(now);
}

// Hit the end wall while driving toward it (did not stop in time).
static void On_Impact(bool in_cruise, uint32_t now)
{
	wall_hit = true;
	thrust = 0;
	if (in_cruise) {
		// The brake never started: the predicted slide was too short.
		brake_a *= IMPACT_BRAKE_FACTOR;
		if (brake_a < BRAKE_A_MIN) brake_a = BRAKE_A_MIN;
	}
	UART_Printf("IMPACT afwd=%d d=%d a=%d\r\n", (int)(imu.a_fwd_g * 100.0f),
	            (int)fwd, (int)(brake_a * 100.0f));
	if (turns < TOTAL_UTURNS && last_side != 0) {
		// Side known (serpentine): start freeing right away, fan full 90.
		open_side = (int8_t)-last_side;
		Enter_UTurn(now);
	} else {
		// First lane end (side unknown) or last wall: stop, then the scan
		// picks the side, then the continuous U-turn.
		Enter_Brake(BR_END, lane_hdg, now, "impact");
	}
}

// Speed-controlled slow drive (CREEP and CROSS): pwm toward v_ref.
static void Drive_Speed(float v_ref)
{
	if (v_close < 0.7f * v_ref)      drive_pwm += CREEP_PWM_STEP;
	else if (v_close > 1.3f * v_ref) drive_pwm -= CREEP_PWM_STEP;
	if (drive_pwm < CREEP_PWM_MIN)   drive_pwm = CREEP_PWM_MIN;
	if (drive_pwm > 255.0f)          drive_pwm = 255.0f;
}

static void Run_Tick(uint32_t now, bool us_new)
{
	uint32_t in_state = now - t_state;
	Coast_Update(now);                      // learns the rotation braking after a U-turn

	switch (st) {
	case ST_SPOOL:
		// Skirt inflates; the hover tilt differs from the floor tilt, so the
		// accelerometer zero is measured again while hovering.
		Lift_Set(true);
		thrust = 0;
		Beam_Set(AngleDiff(lane_hdg, imu.yaw_deg), CRUISE_MAX_BEAM_DEG);
		if (in_state >= LIFT_SPOOL_MS - HOVER_ZERO_MS) {
			hz_lat += imu.a_lat_g; hz_fwd += imu.a_fwd_g; hz_n++;
		}
		if (in_state >= LIFT_SPOOL_MS) {
			if (hz_n > 0U) {
				acc_bias_lat += (float)ACC_LAT_SIGN * (hz_lat / (float)hz_n) * ACC_LSB_PER_G;
				acc_bias_fwd += (float)ACC_FWD_SIGN * (hz_fwd / (float)hz_n) * ACC_LSB_PER_G;
			}
			Enter_Cruise(now);
		}
		break;

	case ST_CRUISE: {
		thrust = THRUST_CRUISE_PWM;
		float off = (in_state > LAT_SETTLE_MS) ? Lat_Offset() : 0.0f;
		Beam_Set(Steer(lane_hdg + off, lane_hdg), CRUISE_MAX_BEAM_DEG);
		if (!fresh) fresh = Look_Done(now);
		if (!cruise_aligned) {
			// Just out of a U-turn: let the craft line up with the lane first.
			// Until then the US may see a side wall: no brake / impact / stall.
			float hull = AngleDiff(imu.yaw_deg, lane_hdg);
			if (fabsf(hull) < CRUISE_ALIGN_DEG || in_state > CRUISE_ALIGN_MAX_MS) {
				cruise_aligned = true;
				fresh = false;                  // fresh pings from the lined-up beam
				Look_Start(beam_cmd, CRUISE_MAX_BEAM_DEG, now);
				UART_Printf("Aligned (hull %d deg) after %u ms\r\n", (int)hull, (unsigned)in_state);
			}
			break;
		}
		if (Impact_Check()) { On_Impact(true, now); break; }
		if (!fresh) break;
		if (!us_new) break;
		if (!fwd_ok) { Speed_Reset(); break; }
		near_wall = fwd < IMPACT_NEAR_CM;
		Speed_Add(fwd, now);
		if (fwd < US_NONE_CM && fwd - Slide_Cm(v_close) <= END_STOP_CM) {
			Enter_Brake(BR_END, lane_hdg, now, "end");
			break;
		}
#if REPOS_ENABLE
		// Stalled in the lane (full thrust, hardly closing on the end wall):
		// probably rubbing a side wall -> re-centre. Not near the end wall.
		if (in_state > REPOS_AFTER_MS && sp_n >= 3U && fwd < US_NONE_CM &&
		    fwd > REPOS_MIN_FWD_CM && v_close < REPOS_V_STALL_MPS &&
		    repos_n < REPOS_MAX_PER_LANE) {
			if (t_stall_v == 0) t_stall_v = now;
			else if ((uint32_t)(now - t_stall_v) >= REPOS_HOLD_MS) {
				repos_n++;
				UART_Printf("Stalled (v=%d) at d=%d: re-centre\r\n",
				            (int)(v_close * 100.0f), (int)fwd);
				Enter_Repos_Scan(now);
			}
		} else {
			t_stall_v = 0;
		}
#endif
		break;
	}

	case ST_RSCAN: {
		// Craft resting (lift off): measure both side walls.
		thrust = 0;
		if (!Look_Done(now)) break;
		float d = US_ReadCm();
		float dev = AngleDiff(imu.yaw_deg + beam_cmd, lane_hdg + (float)scan_side[scan_phase] * 90.0f);
		if (d < US_NONE_CM) d *= cosf(dev * DEG2RAD);
		scan_d[scan_phase] = d;
		UART_Printf("  side %d: %d cm\r\n", (int)scan_side[scan_phase], (int)d);
		if (scan_phase == 0U) {
			scan_phase = 1;
			Scan_Look(1, now);
			break;
		}
		// Side with the greatest distance = where the centre is.
		uint8_t big = (scan_d[0] > scan_d[1]) ? 0U : 1U;
		float d_big = scan_d[big], d_small = scan_d[1U - big];
		if (d_big >= US_NONE_CM || d_small >= US_NONE_CM ||
		    (d_big - d_small) * 0.5f < REPOS_MIN_OFF_CM) {
			// Already centred (or a side not measured): not a side-wall stall.
			UART_Puts("Re-centre: no move\r\n");
			Enter_Cruise(now);
			break;
		}
		// Centred = d_big shrinks to (d_big + d_small) / 2. Driving at
		// REPOS_ANGLE_DEG, the US looks diagonally at that same wall:
		// lateral gap = beam distance * sin(angle).
		float sin_a = sinf(REPOS_ANGLE_DEG * DEG2RAD);
		repos_beam_cm = 0.5f * (d_big + d_small) / sin_a;
		repos_hdg = lane_hdg + (float)scan_side[big] * REPOS_ANGLE_DEG;
		UART_Printf("Re-centre to %d: off %d cm, stop at beam %d cm\r\n",
		            (int)scan_side[big], (int)((d_big - d_small) * 0.5f), (int)repos_beam_cm);
		tries = 0;
		Enter_Drive(ST_RDRIVE, repos_hdg, CREEP_PWM_START, now);
		break;
	}

	case ST_RDRIVE: {
		// Diagonal toward the centre, slow (speed controlled), fan + US held
		// on repos_hdg. Stops early by the predicted slide.
		Beam_Set(Steer(repos_hdg, repos_hdg), CRUISE_MAX_BEAM_DEG);
		thrust = ((int32_t)(now - t_thrust) >= 0) ? (uint8_t)drive_pwm : 0U;
		if (in_state > REPOS_MAX_MS) {
			UART_Puts("Re-centre: timeout\r\n");
			Enter_Cruise(now);
			break;
		}
		if (!fresh) { fresh = Look_Done(now); break; }
		if (!us_new || !fwd_ok) break;
		Speed_Add(fwd, now);
		if (thrust != 0U) Drive_Speed(REPOS_V_MPS);
		if (fwd < US_NONE_CM && fwd - Slide_Cm(v_close) <= repos_beam_cm) {
			UART_Printf("Re-centred: beam %d cm\r\n", (int)fwd);
			Enter_Cruise(now);          // back to the lane heading, full thrust
		}
		break;
	}

	case ST_CREEP:
	case ST_CROSS: {
		bool cross = (st == ST_CROSS);
		float hdg = cross ? cross_hdg : lane_hdg;
		float off = (!cross && lat_on) ? Lat_Offset() : 0.0f;
		Beam_Set(Steer(hdg + off, hdg), CRUISE_MAX_BEAM_DEG);
		thrust = ((int32_t)(now - t_thrust) >= 0) ? (uint8_t)drive_pwm : 0U;
		if (in_state > (cross ? CROSS_MAX_MS : CREEP_MAX_MS)) {
			Enter_Brake(cross ? BR_CROSS : BR_END, hdg, now, "timeout");
			break;
		}
		if (!cross && Impact_Check()) { On_Impact(false, now); break; }
		if (!fresh) { fresh = Look_Done(now); break; }
		if (!us_new || !fwd_ok) break;
		if (!cross) near_wall = fwd < IMPACT_NEAR_CM;
		Speed_Add(fwd, now);
		if (thrust != 0U) Drive_Speed(cross ? CROSS_V_MPS : CREEP_V_MPS);
		float stop_cm = cross ? CROSS_STOP_CM : END_STOP_CM;
		if (fwd < US_NONE_CM && fwd - Slide_Cm(v_close) <= stop_cm)
			Enter_Brake(cross ? BR_CROSS : BR_END, hdg, now, cross ? "cross" : "creep");
		break;
	}

	case ST_BRAKE: {
		// Lift off, thrust off, beam kept on the axis to watch the distance.
		thrust = 0;
		Beam_Set(Steer(brake_ref, brake_ref), CRUISE_MAX_BEAM_DEG);
		if (brake_ctx == BR_END && !wall_hit && Impact_Check()) {
			wall_hit = true;                    // slid into the wall while braking
			UART_Printf("IMPACT while braking afwd=%d\r\n", (int)(imu.a_fwd_g * 100.0f));
		}
		if (us_new) {
			if (fwd_ok && us_prev >= 0.0f && fabsf(fwd - us_prev) <= STILL_US_CM) {
				if (us_steady < 255U) us_steady++;
			} else {
				us_steady = 0;
			}
			us_prev = fwd_ok ? fwd : -1.0f;
		}
		bool us_still = !fwd_ok || us_steady >= 2U;
		bool imu_still = fabsf(imu.rate_dps) < STILL_RATE_DPS &&
		                 fabsf(imu.a_fwd_g) < STILL_ACC_G && fabsf(imu.a_lat_g) < STILL_ACC_G;
		if (!(us_still && imu_still)) t_still = 0;
		else if (t_still == 0)        t_still = now;
		bool stopped = in_state >= BRAKE_MIN_MS && t_still != 0 &&
		               (uint32_t)(now - t_still) >= STILL_HOLD_MS;
		if (stopped || in_state >= BRAKE_MAX_MS) Brake_Done(now);
		break;
	}

	case ST_SCAN: {
		thrust = 0;
		if (!Look_Done(now)) break;
		float d = US_ReadCm();
		float dev = AngleDiff(imu.yaw_deg + beam_cmd, lane_hdg + (float)scan_side[scan_phase] * 90.0f);
		if (d < US_NONE_CM) d *= cosf(dev * DEG2RAD);
		scan_d[scan_phase] = d;
		UART_Printf("  side %d: %d cm\r\n", (int)scan_side[scan_phase], (int)d);
		if (scan_phase == 0U) {
			scan_phase = 1;
			Scan_Look(1, now);
			break;
		}
		// Both sides measured.
		float d_a = scan_d[0], d_b = scan_d[1];
		int8_t expect = (last_side != 0) ? (int8_t)-last_side : 0;
		bool open_a = d_a > SIDE_OPEN_MIN_CM, open_b = d_b > SIDE_OPEN_MIN_CM;
		if (!open_a && !open_b && no_open < 2U && !wall_hit) {
			// No opening on either side: not at the end of the lane yet.
			no_open++;
			UART_Puts("No opening: creep on\r\n");
			tries = 0;
			Enter_Drive(ST_CREEP, lane_hdg, CREEP_PWM_START, now);
			break;
		}
		no_open = 0;
		if (fabsf(d_a - d_b) >= SIDE_DIFF_CM || expect == 0)
			open_side = (d_a > d_b) ? scan_side[0] : scan_side[1];
		else
			open_side = expect;                 // too close to call: serpentine
		if (expect != 0 && open_side != expect)
			UART_Puts("Warning: scan disagrees with alternation\r\n");
		UART_Printf("U-turn to %d\r\n", (int)open_side);
		Enter_UTurn(now);
		break;
	}

	case ST_ROT1:
#if UTURN_CROSS
		// The cross mode stops half way (brake before ROT2): not after a
		// wall hit, the drift could leave the craft stuck.
		if (!wall_hit) {
			if (Rotate_Tick(90.0f, false, now)) {
				cross_hdg = lane_hdg + (float)(turn_map * open_side) * 90.0f;
				tries = 0;
				// Lift stays on: carry the rotation straight into the crossing.
				Enter_Drive(ST_CROSS, cross_hdg, CREEP_PWM_START, now);
				t_thrust = now;
			}
			break;
		}
#endif
		// Single continuous rotation: lift on, fan at a full 90 deg, never
		// stopped or swung to look until 180 deg are done (Rotate_Tick ends
		// on the gyro, not on a time), then straight down the new lane.
		if (Rotate_Tick(180.0f, true, now)) {
			UART_Printf("U-turn done: turned %d deg in %u ms, r=%d lead=%d (side %d, rot %d)\r\n",
			            (int)(imu.yaw_deg - rot_yaw0), (unsigned)(now - t_state),
			            (int)imu.rate_dps, (int)Turn_Lead((float)rot_sign * imu.rate_dps),
			            (int)open_side, (int)rot_sign);
			Coast_Start(now);
			if (turn_map != 0 && rot_sign != turn_map * open_side)
				UART_Puts("Note: rotated the other way than the first turn\r\n");
			Finish_UTurn(rot_sign != 0 ? rot_sign : (int8_t)(turn_map * open_side), now);
		}
		break;

	case ST_ROT2:
		if (Rotate_Tick(180.0f, false, now)) Finish_UTurn((int8_t)(turn_map * open_side), now);
		break;

	case ST_DONE:
	default:
		Lift_Set(false);
		thrust = 0;
		Beam_Set(0.0f, 90.0f);
		PORTB |= (1 << FINISH_LED);
		break;
	}

	lat_on = (st == ST_CREEP) || (st == ST_CRUISE && (uint32_t)(now - t_state) > LAT_SETTLE_MS);
	Thrust_Set(thrust);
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
	UART_Puts("\r\nENGR290 T11 TRACK RUN\r\n");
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

	uint32_t t_loop = millis(), t_tel = t_loop, t_run = t_loop;
	uint8_t us_seen = US_Count();

#if APP_MODE == 1
	(void)t_run; (void)us_seen; (void)Run_Tick;
	while (1) {
		uint32_t now = millis();
		if ((uint32_t)(now - t_loop) < LOOP_MS) continue;
		t_loop = now;
		IMU_Update(0.0f);
		Beam_Set(Steer(Lat_Offset(), 0.0f), CRUISE_MAX_BEAM_DEG);
		if ((uint32_t)(now - t_tel) >= 200U) {
			t_tel = now;
			float f = US_NONE_CM;
			bool ok = Fwd_Cm(0.0f, &f);
			UART_Printf("yaw=%d r=%d alat=%d afwd=%d vl=%d yl=%d beam=%d us=%d f=%d\r\n",
			            (int)(imu.yaw_deg * 10.0f), (int)imu.rate_dps,
			            (int)(imu.a_lat_g * 100.0f), (int)(imu.a_fwd_g * 100.0f),
			            (int)(imu.v_lat_mps * 100.0f), (int)(imu.y_lat_m * 100.0f),
			            (int)beam_cmd, (int)US_ReadCm(), ok ? (int)f : -1);
		}
	}
#else
	Lift_Set(true);
	Go(ST_SPOOL, millis());

	while (1) {
		uint32_t now = millis();
		if ((uint32_t)(now - t_loop) < LOOP_MS) continue;
		t_loop += LOOP_MS;
		if ((uint32_t)(now - t_loop) > 5U * LOOP_MS) t_loop = now;   // resync

		// The side drift is measured along the axis being driven.
		IMU_Update(st == ST_CROSS ? cross_hdg : lane_hdg);
		uint8_t c = US_Count();
		bool us_new = (c != us_seen);
		us_seen = c;
		float axis = (st == ST_CROSS)  ? cross_hdg :
		             (st == ST_RDRIVE) ? repos_hdg :
		             (st == ST_BRAKE)  ? brake_ref : lane_hdg;
		fwd = US_NONE_CM;
		fwd_ok = Fwd_Cm(axis, &fwd);

		if (st != ST_DONE && (uint32_t)(now - t_run) >= RUN_MAX_MS) {
			UART_Puts("Run time over\r\n");
			Go(ST_DONE, now);
		}

		Run_Tick(now, us_new);

		if ((uint32_t)(now - t_tel) >= TELEMETRY_MS) {
			t_tel = now;
			UART_Printf("%s T%u y=%d h=%d b=%d f=%d v=%d vl=%d p=%u\r\n",
			            ST_NAME[st], (unsigned)turns,
			            (int)(imu.yaw_deg * 10.0f), (int)(lane_hdg * 10.0f),
			            (int)beam_cmd, fwd_ok ? (int)fwd : -1,
			            (int)(v_close * 100.0f), (int)(imu.v_lat_mps * 100.0f),
			            (unsigned)thrust);
		}
	}
#endif
	return 0;
}
