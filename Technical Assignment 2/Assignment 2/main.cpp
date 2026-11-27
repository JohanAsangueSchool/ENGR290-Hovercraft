/*
 * Assignment 2
 * main.cpp
 *
 * Author : Team 11
 */

/*
IMU: P7
Servo Motor port: P9, PB1 (OC1A)
*/

#include <avr/io.h>

#define F_CPU 16000000UL
#define TIMER1_TOP 2500U

#define SAMPLE_MS 10          // 100 Hz sensor loop
#define DT 0.010f
#define PRINT_MS 1500 // attitude/accel print period
#define DIST_MS 1000 // distance report period

#define CAL_SAMPLES 200 // Calibration sample

#define MPU_ADDR  0x68
#define ACC_BIT_PER_G 16384.0f // +-2 g range
#define GYRO_BIT_PER_DPS 131.0f // +-250 deg/s range

#define D3_LOW_G 0.11f
#define D3_HIGH_G 1.11f

#define YAW_SERVO_LIMIT 80.0f
#define YAW_LED_LIMIT 85.0f

#define ALPHA_FILTER 0.98f
#define RAD2DEG 57.2957795f

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <util/atomic.h>

#include <stdlib.h>
#include <math.h>

typedef struct { int ax, ay, az, gx, gy, gz; } raw_t;
typedef struct { float ax, ay, az, gx, gy, gz, roll, pitch, yaw, velox, distx; int still; } printable_t;

static volatile uint32_t ms_ticks;

ISR(TIMER0_COMPA_vect) { ms_ticks++; }
	
uint32_t millis()
{
	uint32_t m;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { m = ms_ticks; }
	return m;
}

void Timer0_Init()
{
	TCCR0A = (1 << WGM01);
	TCCR0B = (1 << CS01) | (1 << CS00);
	TIMSK0 = (1 << OCIE0A);
	OCR0A  = 249;
}

void Timer1_Init() {
	ICR1 = TIMER1_TOP;
	TCCR1A |= (1 << COM1A1) | (1 << WGM11);
	TCCR1B |= (1 << WGM13) | (1 << WGM12) | (1 << CS12);
}

void Timer2_Init() {
	TCCR2A |= (1 << COM2A1) | (1 << COM2A0) | (1 << WGM21) | (1 << WGM20);
	TCCR2B |= (1 << CS20);
}

void USART_Init(unsigned int baud) {
	uint16_t ubrr = (F_CPU / (baud * 16UL)) - 1;
	
	UBRR0 = ubrr;
	UCSR0B |= (1 << TXEN0);
	UCSR0C |= (3 << UCSZ00);
}

void USART_SendChar(unsigned char data) {
	while (!(UCSR0A & (1<<UDRE0)));
	UDR0 = data;
}

void USART_SendMessage(const char* message) {
	while(*message) USART_SendChar(*(message++));
}

void USART_SendFloat(float v, uint8_t prec)
{
	char buf[16];
	dtostrf(v, 1, prec, buf);
	USART_SendMessage(buf);
}

void TWI_Init(void)
{
	TWSR = 0x00;
	TWBR = 72;
	TWCR = (1 << TWEN);
}

void TWI_Start(uint8_t address)
{
	TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
	while (!(TWCR & (1 << TWINT)));

	TWDR = address;
	TWCR = (1 << TWINT) | (1 << TWEN);
	while (!(TWCR & (1 << TWINT)));
}

void TWI_Write(uint8_t data)
{
	TWDR = data;
	TWCR = (1 << TWINT) | (1 << TWEN);
	while (!(TWCR & (1 << TWINT)));
}

uint8_t TWI_Read_Ack(void)
{
	TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWEA);
	while (!(TWCR & (1 << TWINT)));
	return TWDR;
}

uint8_t TWI_Read_Nack(void)
{
	TWCR = (1 << TWINT) | (1 << TWEN);
	while (!(TWCR & (1 << TWINT)));
	return TWDR;
}

void TWI_Stop(void)
{
	TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWSTO);
}

void MPU_Write_Reg(uint8_t reg, uint8_t value)
{
	TWI_Start((MPU_ADDR << 1) | 0);
	TWI_Write(reg);
	TWI_Write(value);
	TWI_Stop();
	_delay_ms(2);
}

void MPU_Read_Regs(raw_t *r)
{
	uint8_t b[14];
	
	TWI_Start((MPU_ADDR << 1) | 0);
	TWI_Write(0x3B);
	TWI_Start((MPU_ADDR << 1) | 1);

	for (uint8_t i = 0; i < 14; i++)
	{
		if (i < 13) b[i] = TWI_Read_Ack();
		else b[i] = TWI_Read_Nack();
	}

	TWI_Stop();
	
	r->ax = (int16_t)((b[0] << 8) | b[1]);
	r->ay = (int16_t)((b[2] << 8) | b[3]);
	r->az = (int16_t)((b[4] << 8) | b[5]);
	r->gx = (int16_t)((b[8]  << 8) | b[9]);
	r->gy = (int16_t)((b[10] << 8) | b[11]);
	r->gz = (int16_t)((b[12] << 8) | b[13]);
}

void MPU_Init(void)
{
	_delay_ms(100);

	// X-gyro PLL clock
	MPU_Write_Reg(0x6B, 0x01);

	// Digital low-pass filter
	MPU_Write_Reg(0x1A, 0x03);

	// Gyroscope: ±250 degrees/second
	MPU_Write_Reg(0x1B, 0x00);
	
	// Accelerometer: ±2 g
	MPU_Write_Reg(0x1C, 0x00);

	// Sample-rate divider 1 kHz / (1+9) = 100 Hz
	MPU_Write_Reg(0x19, 0x09);
}

void MPU_Calibrate(raw_t* r, float* gbx, float* gby, float* gbz) {
	for (uint16_t i = 0; i < CAL_SAMPLES; i++) {
		MPU_Read_Regs(r);
		gbx += r->gx; gby += r->gy; gbz += r->gz;
		_delay_ms(SAMPLE_MS);
	}
	
	*gbx /= CAL_SAMPLES; *gby /= CAL_SAMPLES; *gbz /= CAL_SAMPLES;
}

void Servo_Init() {
	DDRB |= (1 << PB1);
}

void Servo_SetAngle(float a) {
	if (a >= -YAW_SERVO_LIMIT && a <= YAW_SERVO_LIMIT) {
		OCR1A = (((a * 10 / 9) + 150) * 25) / 40;
	}
}

void Leds_Init() {
	DDRB |= (1 << PB3);
	DDRB |= (1 << PB5);
}

uint8_t D3_Value_From_AX(float ax_g) {
	float a = fabsf(ax_g);
	if (a <= D3_LOW_G)  return 0;
	if (a >= D3_HIGH_G) return 255;
	return (uint8_t)((a - D3_LOW_G) / (D3_HIGH_G - D3_LOW_G) * 255.0f);
}

void Printable_From_Raw(raw_t* in, printable_t* out, float gbx, float gby, float gbz) {
	out->ax = in->ax / ACC_BIT_PER_G;
	out->ay = in->ay / ACC_BIT_PER_G;
	out->az = in->az / ACC_BIT_PER_G;
	
	out->gx = (in->gx - gbx) / GYRO_BIT_PER_DPS;
	out->gy = (in->gy - gby) / GYRO_BIT_PER_DPS;
	out->gz = (in->gz - gbz) / GYRO_BIT_PER_DPS;
	
	out->roll = ALPHA_FILTER * (out->roll + out->gx * DT) + (1.0f - ALPHA_FILTER) * atan2f(out->ay, out->az) * RAD2DEG;
	out->pitch = ALPHA_FILTER * (out->pitch + out->gy * DT) + (1.0f - ALPHA_FILTER) * atan2f(-out->ax, sqrtf(out->ay * out->ay + out->az * out->az)) * RAD2DEG;
	out->yaw += out->gz * DT;
	
	if(out->yaw >= 180.0f) out->yaw -= 360.0f;
	if(out->yaw < -180.0f) out->yaw += 360.0f;
	
	float ax_c = out->ax + sinf(out->pitch / RAD2DEG);
	
	if (fabsf(ax_c) < 0.03f) {
		ax_c = 0.0f;

		if (out->still < 25) out->still++;
		else out->velox = 0.0f;
	} else {
		out->still = 0;
	}
	
	out->velox += ax_c * 9.80665f * DT ;
	out->distx += out->velox * DT;
}

int main(void)
{
	float gbx = 0, gby = 0, gbz = 0;
	raw_t r;
	printable_t p;
	
	sei();
	
	Timer0_Init();
	Timer1_Init();
	Timer2_Init();
	USART_Init(9600);
	TWI_Init();
	Leds_Init();
	Servo_Init();
	MPU_Init();
	MPU_Calibrate(&r, &gbx, &gby, &gbz);
	
	MPU_Read_Regs(&r);
	p.ax = r.ax / ACC_BIT_PER_G;
	p.ay = r.ay / ACC_BIT_PER_G;
	p.az = r.az / ACC_BIT_PER_G;
	p.roll = atan2f(p.ay, p.az) * RAD2DEG;
	p.pitch = atan2f(-p.ax, sqrtf(p.ay * p.ay + p.az * p.az)) * RAD2DEG;
	p.yaw = 0.0f;
	p.velox = 0;
	p.distx = 0;
	p.still = 0;
	
	USART_SendMessage("Ready\r\n");
	uint32_t t_sample = millis(), t_print = t_sample, t_dist = t_sample;
	
    while (1) 
    {
		uint32_t now = millis();
		
		 if ((uint32_t)(now - t_sample) >= SAMPLE_MS) {
			 t_sample = now;
			 
			 MPU_Read_Regs(&r);
			 Printable_From_Raw(&r, &p, gbx, gby, gbz);
			 
			 Servo_SetAngle(p.yaw);
			 
			 if (p.yaw > YAW_LED_LIMIT || p.yaw < -YAW_LED_LIMIT) PORTB |= (1 << PB5);
			 else PORTB &= ~(1 << PB5);
			 
			 OCR2A = D3_Value_From_AX(p.ax);
		 }
		 
		 if ((uint32_t)(now - t_print) >= PRINT_MS) {
			 t_print = now;
			 
			 USART_SendMessage("Roll="); USART_SendFloat(p.roll, 2);
			 USART_SendMessage(" Pitch="); USART_SendFloat(p.pitch, 2);
			 USART_SendMessage(" Yaw="); USART_SendFloat(p.yaw, 2);
			 USART_SendMessage(" degs; Ax="); USART_SendFloat(p.ax, 2);
			 USART_SendMessage(" Ay="); USART_SendFloat(p.ay, 2);
			 USART_SendMessage(" Az="); USART_SendFloat(p.az, 2);
			 USART_SendMessage(" g\r\n");
		 }
		 
		 if ((uint32_t)(now - t_dist) >= DIST_MS) {
			 t_dist = now;
			 USART_SendMessage("Distance X="); USART_SendFloat(p.distx, 2);
			 USART_SendMessage(" m\r\n");
		 }
    }
}