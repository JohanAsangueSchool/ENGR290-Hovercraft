/*
 * Final_Project.cpp
 *
 * Author : Team 11
 */ 

#define F_CPU 16000000UL

#include <avr/interrupt.h>
#include <avr/io.h>
#include <util/atomic.h>
#include <util/delay.h>

#include <math.h>

/* TRACK CONFIG */

#define LANES_COUNT 4
#define TURNS_ANGLE_DEG 90.0f
#define STOP_DIST_CM 25.0f
#define TURN_START_DIST_CM 45.0f
#define BAR_MAX_DIST_CM 50.0f
#define BAR_STOP_DELAY_MS 500U
#define EXIT_MIN_DIST_CM 100.0f

/* HOVERCRAFT PHYSICS */

#define BRAKE_DECEL_MS2 1.5f
#define ACCEL_STOP 0.7f
#define YAW_RATE_STOP 5.0f
#define STOP_DELAY_MS 350U
#define STOP_TIMEOUT_MS 2000U
#define TURN_DEG 80.0f
#define TURN_DELAY_MS 1500U
#define AFTER_EXIT_DELAY_MS 70U

/* PINS CONFIG */

#define LIFT_FAN_PIN PD4
#define THRUST_FAN_PIN PD6 // OC0A
#define SERVO_PIN PB1 // OC1A
#define FRONT_TOP_US_TRIG_PIN PB5
#define LEFT_US_TRIG_PIN PB3
#define FRONT_US_ECHO_PIN PD3 // INT1
#define LEFT_US_ECHO_PIN PD2 // INT0
#define TOP_US_ECHO_PIN PB0 // PCINT0

/* THRUST CONFIG */

#define THRUST_CRUISE_PWM 255U
#define THRUST_TURN_PWM 255U

/* SERVO CONFIG */

#define SERVO_REFRESH_US 20000
#define SERVO_CENTER_US 1500
#define SERVO_US_PER_DEG 10
#define SERVO_LIMIT_DEG 90.0f
#define SERVO_TURN_DELAY_MS 1000U

/* US CONFIG */

#define US_READINGS_COUNT 3
#define US_PERIOD_MS 60U
#define US_ECHO_TIMEOUT_MS 35U
#define US_MAX 5830U
#define US_MAX_CM 400.0f
#define US_NONE 11326U
#define US_NONE_CM 777.0f
#define SOUND_SPEED_CM_PER_US 0.0343f

/* IMU CONFIG */

#define IMU_ADDR 0x68
#define IMU_ACC_LSB_PER_G 16384.0f // +-2 g
#define IMU_GYRO_LSB_PER_DPS 65.5f // +-500 deg/s
#define IMU_CAL_SAMPLES 300U
#define IMU_CAL_MAX_STD_DPS 5.0f // gyro noise above this: craft moved, redo
#define IMU_CAL_TRIES 5U
#define IMU_ACC_FWD_AXIS 0
#define IMU_GYRO_Z_SIGN -1
#define IMU_ACC_FWD_SIGN 1
#define GRAVITY 9.80665f
#define TWI_TIMEOUT 20000U


/* FAN UTILS */

static volatile bool lifted;
static volatile uint8_t thrust;

static void Fans_Init(void) {
	// Lift
	DDRD |= (1 << LIFT_FAN_PIN);
	PORTD &= ~(1 << LIFT_FAN_PIN);
	
	// Thrust, Fast PWM Non-Inverting Timer 0
	DDRD |= (1 << THRUST_FAN_PIN);
	PORTD &= ~(1 << THRUST_FAN_PIN);
	
	TCCR0A = (1 << WGM01) | (1 << WGM00);
	TCCR0B = (1 << CS01) | (1 << CS00);
	OCR0A = 0;
	lifted = false;
}

static void LiftFan_Set(bool on) {
	if (on) PORTD |= (1 << LIFT_FAN_PIN);
	else PORTD &= ~(1 << LIFT_FAN_PIN);
	lifted = on;
}

static void ThrustFan_Set(uint8_t pwm) {
	if (pwm == 0U) {
		TCCR0A &= ~(1 << COM0A1); // Disconnect Port
	} else {
		OCR0A = pwm;
		TCCR0A |= (1 << COM0A1);  // Connect Port
	}
	
	thrust = pwm;
}

/* SERVO UTILS */

static void Servo_Init() {
	DDRB |= (1 << SERVO_PIN);
	
	// Fast PWM Non-Inverting Timer 1 with 0.5 us period
	ICR1 = SERVO_REFRESH_US * 2U;
	TCCR1A = (1 << COM1A1) | (1 << WGM11);
	TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);
	OCR1A = SERVO_CENTER_US * 2;
}

static void Servo_Set(float angle) {
	if (angle > SERVO_LIMIT_DEG) angle = SERVO_LIMIT_DEG;
	else if (angle < -SERVO_LIMIT_DEG) angle = -SERVO_LIMIT_DEG;
	
	uint16_t pulse = (uint16_t)(((float)SERVO_CENTER_US + angle * (float)SERVO_US_PER_DEG) * 2.0f);
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) OCR1A = pulse;
}

/* US UTILS */

static volatile uint16_t us_ms = 0;
static volatile bool front_us_reading = false, left_us_reading = false, top_us_reading = false;
static volatile uint16_t front_us_start, left_us_start, top_us_start;
static volatile uint16_t front_us_readings[US_READINGS_COUNT], left_us_readings[US_READINGS_COUNT], top_us_readings[US_READINGS_COUNT];

static void US_ClearReadings() {
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		for(int i = 0; i < US_READINGS_COUNT; i++)
		{
			front_us_readings[i] = US_NONE;
			left_us_readings[i] = US_NONE;
			top_us_readings[i] = US_NONE;
		}
	}
}

static void US_StoreReading(volatile uint16_t* readings_cm, uint16_t value) {
	for(int i = 0; i < US_READINGS_COUNT - 1; i++)
	readings_cm[i] = readings_cm[i + 1];
	readings_cm[US_READINGS_COUNT - 1] = value;
}

static void US_CheckTimeout(volatile bool* reading, volatile uint16_t* readings, uint16_t ms) {
	if (*reading && ms > US_ECHO_TIMEOUT_MS) {
		US_StoreReading(readings, US_NONE);
		*reading = false;
	}
}

static void US_Init() {
	DDRB |= (1 << FRONT_TOP_US_TRIG_PIN) | (1 << LEFT_US_TRIG_PIN);
	DDRD &= ~(1 << FRONT_US_ECHO_PIN);
	DDRD &= ~(1 << LEFT_US_ECHO_PIN);
	DDRB &= ~(1 << TOP_US_ECHO_PIN);
	
	EICRA = (1 << ISC10) | (1 << ISC00);
	EIFR = (1 << INTF1) | (1 << INTF0);
	EIMSK = (1 << INT1)  | (1 << INT0);
	PCIFR = (1 << PCIF0);
	PCICR = (1 << PCIE0);
	PCMSK0 = (1 << PCINT0);
	
	TCCR2A = (1 << WGM21);
	TCCR2B = (1 << CS22); // 4 us period
	OCR2A = 249; // 1 ms total period
	TIMSK2 = (1 << OCIE2A);
	
	US_ClearReadings();
}

static void US_Trig() {
	if(!front_us_reading && !left_us_reading && !top_us_reading) {
		ATOMIC_BLOCK(ATOMIC_RESTORESTATE) us_ms = 0;
		
		PORTB |= (1 << FRONT_TOP_US_TRIG_PIN);
		PORTB |= (1 << LEFT_US_TRIG_PIN);
		_delay_us(10);
		PORTB &= ~(1 << FRONT_TOP_US_TRIG_PIN);
		PORTB &= ~(1 << LEFT_US_TRIG_PIN);
	}
}

static void US_Event(bool high, volatile bool* reading, volatile uint16_t* start, volatile uint16_t* readings) {
	uint8_t t = TCNT2;
	uint16_t ms = us_ms;
	if ((TIFR2 & (1 << OCF2A)) && t < 125) ms++; // compare match pending
	uint16_t now = t + ms * 250U;
	
	if (high) {
		*reading = true;
		*start = now;
	} else if(*reading) {
		US_StoreReading(readings, now - *start);
		*reading = false;
	}
}

static float US_ReadCM(volatile uint16_t *readings) {
	uint8_t valid_count = 0;
	uint16_t sorted_readings[US_READINGS_COUNT];
	
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		for(int i = 0; i < US_READINGS_COUNT; i++) {
			if (readings[i] <= US_MAX) sorted_readings[valid_count++] = readings[i];
		}
	}
	
	if (valid_count <= (US_READINGS_COUNT / 2U)) return US_NONE_CM; // Invalid Readings
	
	for (int i = 1; i < valid_count; i++) {
		uint16_t key = sorted_readings[i];
		int j = i - 1;
		while (j >= 0 && sorted_readings[j] > key) {
			sorted_readings[j + 1] = sorted_readings[j];
			j--;
		}
		sorted_readings[j + 1] = key;
	}
	
	// Return median of readings
	if (valid_count % 2 != 0) return sorted_readings[valid_count / 2] * 2.0f * SOUND_SPEED_CM_PER_US;
	else return (sorted_readings[(valid_count - 1) / 2] + sorted_readings[valid_count / 2]) * SOUND_SPEED_CM_PER_US;
}

static float FrontUS_ReadCM() {
	return US_ReadCM(front_us_readings);
}
static float LeftUS_ReadCM() {
	return US_ReadCM(left_us_readings);
}
static float TopUS_ReadCM() {
	return US_ReadCM(top_us_readings);
}

static volatile uint16_t imu_ms = 0, stop_state_ms = 0, stop_state_timeout_ms = 0, turn_state_ms = 0;

ISR(TIMER2_COMPA_vect) {
	us_ms++;
	imu_ms++;
	stop_state_ms++;
	stop_state_timeout_ms++;
	turn_state_ms++;
	
	US_CheckTimeout(&front_us_reading, front_us_readings, us_ms);
	US_CheckTimeout(&left_us_reading, left_us_readings, us_ms);
	US_CheckTimeout(&top_us_reading, top_us_readings, us_ms);
	
	if (!front_us_reading && !left_us_reading && !top_us_reading && us_ms > US_PERIOD_MS) US_Trig();
}

ISR(INT0_vect) {
	US_Event(PIND & (1 << LEFT_US_ECHO_PIN), &left_us_reading, &left_us_start, left_us_readings);
}

ISR(INT1_vect) {
	US_Event(PIND & (1 << FRONT_US_ECHO_PIN), &front_us_reading, &front_us_start, front_us_readings);
}

ISR(PCINT0_vect) {
	US_Event(PINB & (1 << TOP_US_ECHO_PIN), &top_us_reading, &top_us_start, top_us_readings);
}

/* IMU UTILS */

static bool TWI_Wait() {
	uint16_t g = TWI_TIMEOUT;
	while (!(TWCR & (1 << TWINT))) if (--g == 0) return false;
	return true;
}

static bool TWI_Start(uint8_t addr) {
	TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
	if (!TWI_Wait()) return false;
	TWDR = addr;
	TWCR = (1 << TWINT) | (1 << TWEN);
	return TWI_Wait();
}

static void TWI_Stop() {
	TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWSTO);
	uint16_t g = TWI_TIMEOUT;
	while ((TWCR & (1 << TWSTO)) && --g);
}

static bool TWI_Write(uint8_t d) {
	TWDR = d;
	TWCR = (1 << TWINT) | (1 << TWEN);
	return TWI_Wait();
}
static bool TWI_Read(uint8_t *d, bool ack) {
	TWCR = (1 << TWINT) | (1 << TWEN) | (ack ? (1 << TWEA) : 0);
	if (!TWI_Wait()) return false;
	*d = TWDR;
	return true;
}

static bool IMU_Write(uint8_t reg, uint8_t val)
{
	bool ok = TWI_Start(IMU_ADDR << 1) && TWI_Write(reg) && TWI_Write(val);
	TWI_Stop();
	_delay_ms(2);
	return ok;
}

// raw[0..6] = ax, ay, az, temp, gx, gy, gz
static bool IMU_ReadRaw(int16_t raw[7])
{
	uint8_t b[14];
	
	if (!TWI_Start(IMU_ADDR << 1) || !TWI_Write(0x3B) || !TWI_Start((IMU_ADDR << 1) | 1)) {
		TWI_Stop();
		return false;
	}
	
	for (uint8_t i = 0; i < 14; i++) {
		if (!TWI_Read(&b[i], i < 13)) {
			TWI_Stop();
			return false;
		}
	}
	
	TWI_Stop();
	for (uint8_t i = 0; i < 7; i++)
		raw[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
	
	return true;
}

static volatile float imu_gyro_bias_z = 0.0f, imu_acc_bias_fwd = 0.0f;
static volatile bool imu_started;

static bool IMU_Calibrate(void) {
	for (uint8_t attempt = 0; attempt < IMU_CAL_TRIES; attempt++) {
		int16_t raw[7];
		float sg = 0.0f, sg2 = 0.0f, sf = 0.0f;
		uint16_t n = 0;
		for (uint16_t i = 0; i < IMU_CAL_SAMPLES; i++) {
			if (IMU_ReadRaw(raw)) {
				float g = (float)raw[6];
				sg += g; sg2 += g * g;
				sf += (float)raw[IMU_ACC_FWD_AXIS];
				n++;
			}
			_delay_ms(5);
		}
		if (n < IMU_CAL_SAMPLES / 2U) return false;
		float mean = sg / (float)n;
		float var = sg2 / (float)n - mean * mean;
		float std_dps = sqrtf(var > 0.0f ? var : 0.0f) / IMU_GYRO_LSB_PER_DPS;
		if (std_dps <= IMU_CAL_MAX_STD_DPS) {
			imu_gyro_bias_z  = mean;;
			imu_acc_bias_fwd = sf / (float)n;
			imu_started = false;
			return true;
		}
	}
	return false;
}

static bool IMU_Init() {
	TWSR = 0x00;
	TWBR = 72; // 100 kHz
	TWCR = (1 << TWEN);
	_delay_ms(100);
	
	bool mpu_ok = IMU_Write(0x6B, 0x01) && // wake, PLL on X gyro
		IMU_Write(0x1A, 0x03) && // Digital Low-Pass Filter 44 Hz
		IMU_Write(0x1B, 0x08) && // +-500 deg/s
		IMU_Write(0x1C, 0x00) && // +-2 g
		IMU_Write(0x19, 0x09);  // 100 Hz
	
	if (!mpu_ok) return false;
	return IMU_Calibrate();
}

typedef struct {
	float yaw_deg;
	float rate_dps;
	float a_fwd;
	float v_fwd;
} imu_t;

static volatile imu_t imu;
static volatile uint8_t imu_last_timer2 = 255U;

static float IMU_DT() {
	uint16_t ms;
	uint8_t t;

	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		t  = TCNT2;
		ms = imu_ms;
		if ((TIFR2 & (1 << OCF2A)) && t < 125) {
			ms++;
			imu_ms = 0xFFFF;
		} else {
			imu_ms = 0;
		}
	}

	int32_t ticks = (int32_t)ms * 250 + (int16_t)t - (int16_t)imu_last_timer2;
	imu_last_timer2 = t;

	if (!imu_started) {
		imu_started = true;
		return 0.0f;
	}
	
	return (float)ticks * 4e-6f; // 4 us per tick -> seconds
}

static void IMU_Update() {
	int16_t raw[7];
	if (!IMU_ReadRaw(raw)) return;

	float dt = IMU_DT();
	if (dt < 0.0f) dt = 0.0f;
	else if (dt > 0.1f) dt = 0.1f;

	imu.rate_dps = (float)IMU_GYRO_Z_SIGN * ((float)raw[6] - imu_gyro_bias_z) / IMU_GYRO_LSB_PER_DPS;
	imu.yaw_deg += imu.rate_dps * dt;
	imu.a_fwd = (float)IMU_ACC_FWD_SIGN * ((float)raw[IMU_ACC_FWD_AXIS] - imu_acc_bias_fwd) / IMU_ACC_LSB_PER_G * GRAVITY;
	imu.v_fwd += imu.a_fwd * dt;
}

/* Track Run */

typedef enum {
	CRUISE,
	STOP,
	SCAN,
	BAR,
	TURN,
	END,
} state_t;

int main(void)
{
	cli();
	Fans_Init();
	Servo_Init();
	US_Init();
	if (!IMU_Init()) return 1;
	sei();
	
	state_t state = CRUISE;
	state_t after_stop_state;
	int current_yaw_deviation = 0;
	int current_lane = 1;
	int next_u_turn_sign = 0; // 0 for not configured, -1 for left, 1 for right.
	bool u_turn_started = false;
	float start_turn_yaw = 999.0f;
	bool bar_detected = false;
	bool stop_waiting = false;
	bool scan_skip_left = false;
	float scan_left_cm, scan_right_cm;
	
	US_Trig();
	
    while (1) 
    {
	    IMU_Update();
		float front_cm = FrontUS_ReadCM();
		float left_cm = LeftUS_ReadCM();
		float top_cm = TopUS_ReadCM();
		
		float imu_adjusted_yaw = imu.yaw_deg - current_yaw_deviation;
		
		switch(state) {
			case CRUISE:
				{
					if (current_lane > LANES_COUNT) {
						_delay_ms(AFTER_EXIT_DELAY_MS);
						after_stop_state = END;
						state = STOP;
						continue;
					}
					
					if (!bar_detected && top_cm <= BAR_MAX_DIST_CM) {
						after_stop_state = BAR;
						state = STOP;
						continue;
					}
					
					if (current_lane == LANES_COUNT && (left_cm < US_MAX_CM && left_cm >= EXIT_MIN_DIST_CM)) {
						u_turn_started = true;
						state = TURN;
						continue;
					}
					
					if (front_cm < US_MAX_CM) {
						if (next_u_turn_sign == 0 || current_lane >= LANES_COUNT) {
							float stop_cm = STOP_DIST_CM + 100.0f * (next_u_turn_sign == 0 ? (imu.v_fwd * imu.v_fwd) / (2.0f * BRAKE_DECEL_MS2) : 0.0f);
							if (front_cm <= stop_cm) {
								after_stop_state = next_u_turn_sign == 0 ? SCAN : END;
								state = STOP;
								continue;
							}
						}
						
						if (next_u_turn_sign != 0 && front_cm <= TURN_START_DIST_CM) {
							state = TURN;
							continue;
						}
						
						if (thrust != THRUST_CRUISE_PWM) ThrustFan_Set(THRUST_CRUISE_PWM);
						if (!lifted) LiftFan_Set(true);
					}
					
					Servo_Set(-imu_adjusted_yaw);
				}
				break;
			case STOP:
				{
					if (!stop_waiting) {
						LiftFan_Set(false);
						ThrustFan_Set(0U);
						ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
							stop_state_ms = 0;
							stop_state_timeout_ms = 0;
						}
						stop_waiting = true;
					}
					
					uint16_t ms, timeout_ms;
					ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
						ms = stop_state_ms;
						timeout_ms = stop_state_timeout_ms;
					}
					
					if (timeout_ms < STOP_TIMEOUT_MS) {
						if(fabsf(imu.a_fwd) > ACCEL_STOP || fabsf(imu.rate_dps) > YAW_RATE_STOP) {
							ATOMIC_BLOCK(ATOMIC_RESTORESTATE) stop_state_ms = 0;
							continue;
						}
						else if(ms < STOP_DELAY_MS) {
							continue;
						}
					}
					
					imu.v_fwd = 0;
					stop_waiting = false;
					state = after_stop_state;
				}
				break;
			case SCAN:
				{	
					if (!scan_skip_left) {
						Servo_Set(-SERVO_LIMIT_DEG - imu_adjusted_yaw);
						_delay_ms(SERVO_TURN_DELAY_MS);
						US_ClearReadings();
						_delay_ms(US_PERIOD_MS * US_READINGS_COUNT);
						scan_left_cm = FrontUS_ReadCM();
						
						if (scan_left_cm > US_MAX_CM) continue;
					}
					
					scan_skip_left = true;
					
					Servo_Set(SERVO_LIMIT_DEG - imu_adjusted_yaw);
					_delay_ms(SERVO_TURN_DELAY_MS);
					US_ClearReadings();
					_delay_ms(US_PERIOD_MS * US_READINGS_COUNT);
					scan_right_cm = FrontUS_ReadCM();
					
					if (scan_right_cm > US_MAX_CM) continue;
					
					next_u_turn_sign = scan_left_cm > scan_right_cm ? -1 : 1;
					state = TURN;
				}
				break;
			case BAR:
				{
					bar_detected = true;
					_delay_ms(BAR_STOP_DELAY_MS);
					state = CRUISE;
				}
				break;
			case TURN:
				{
					if (start_turn_yaw > 360.0f) {
						start_turn_yaw = imu.yaw_deg;
						ATOMIC_BLOCK(ATOMIC_RESTORESTATE) turn_state_ms = 0;
					}
					
					
					uint16_t ms;
					ATOMIC_BLOCK(ATOMIC_RESTORESTATE) ms = turn_state_ms;
					
					if (ms < TURN_DELAY_MS && fabsf(imu.yaw_deg - start_turn_yaw) < TURNS_ANGLE_DEG) {
						Servo_Set(TURN_DEG * next_u_turn_sign);
						if (thrust != THRUST_TURN_PWM) ThrustFan_Set(THRUST_TURN_PWM);
						if (!lifted) LiftFan_Set(true);
						continue;
					}
					
					start_turn_yaw = 999.0f;
					current_yaw_deviation += next_u_turn_sign * TURNS_ANGLE_DEG;
					
					if (u_turn_started) {
						u_turn_started = false;
						next_u_turn_sign = -next_u_turn_sign;
						current_lane++;
					} else {
						u_turn_started = true;
					}
					
					US_ClearReadings();
					
					for (int i = 0; i < US_READINGS_COUNT; i++)
					{
						IMU_Update();
						Servo_Set(-(imu.yaw_deg - current_yaw_deviation));
						_delay_ms(US_PERIOD_MS);
					}
					
					state = CRUISE;
				}
				break;
			case END:
				return 0;
		}
    }
	
	return 0;
}