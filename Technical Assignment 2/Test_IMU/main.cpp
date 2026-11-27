/*
 * ATmega328P + MPU6050 (I2C)  --  bare-metal avr-gcc
 * Clock: 16 MHz (Arduino Uno / Nano)
 *
 *  Servo  : PB1 / OC1A  (Timer1, 50 Hz, 0.5 us resolution)
 *  D3 LED : PB3 / OC2A  (Timer2, fast PWM ~976 Hz)
 *  LED "L": PB5
 *  MPU6050: SDA = PC4 (A4), SCL = PC5 (A5), AD0 = GND -> address 0x68
 *  UART   : 115200 8N1 (screen + PC output on the same serial link)
 *
 *  Keep the board STILL for ~2 s after reset (gyro/accel calibration).
 *
 *  Build:
 *   avr-gcc -mmcu=atmega328p -Os -DF_CPU=16000000UL -o imu_servo.elf imu_servo.c -lm
 *   avr-objcopy -O ihex -R .eeprom imu_servo.elf imu_servo.hex
 *   avrdude -c arduino -p m328p -P <PORT> -b 115200 -U flash:w:imu_servo.hex
 */
#ifndef F_CPU
#define F_CPU 16000000UL
#endif
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <util/atomic.h>
#include <stdlib.h>
#include <stdint.h>
#include <math.h>

/* ------------------------- configuration ------------------------- */
#define SAMPLE_MS          10          /* 100 Hz sensor loop            */
#define DT                 0.010f
#define PRINT_MS           1500        /* attitude/accel print period   */
#define DIST_MS            1000        /* distance report period        */

#define MPU_ADDR           0x68
#define ACC_LSB_PER_G      16384.0f    /* +-2 g range                   */
#define GYRO_LSB_PER_DPS   131.0f      /* +-250 deg/s range             */
#define G_MS2              9.80665f
#define RAD2DEG            57.2957795f

#define YAW_SERVO_LIMIT    80.0f       /* servo follows yaw up to +-80  */
#define YAW_LED_LIMIT      85.0f       /* LED L on beyond +-85          */

/* Servo calibration: 1500 us = centre. 11.11 us/deg suits a servo that
 * sweeps 180 deg over 500..2500 us. For a 1000..2000 us / 180 deg servo
 * use 5.556. Check that 0 deg and +-80 deg land where expected.        */
#define SERVO_CENTER_US    1500.0f
#define SERVO_US_PER_DEG   11.111f

#define D3_LOW_G           0.11f       /* |ax| below this -> D3 OFF     */
#define D3_HIGH_G          1.11f       /* |ax| above this -> D3 100 %   */

#define ALPHA              0.98f       /* complementary filter weight   */
#define ACC_DEADBAND_G     0.03f       /* ignore tiny linear accel      */
#define STILL_SAMPLES      25          /* 0.25 s quiet -> velocity = 0  */
#define CAL_SAMPLES        200

/* ------------------------- millisecond tick ------------------------ */
static volatile uint32_t ms_ticks;
ISR(TIMER0_COMPA_vect) { ms_ticks++; }

static void timer0_init(void)
{
    TCCR0A = (1 << WGM01);                 /* CTC                       */
    OCR0A  = 249;                          /* 16 MHz / 64 / 250 = 1 kHz */
    TCCR0B = (1 << CS01) | (1 << CS00);    /* /64                       */
    TIMSK0 = (1 << OCIE0A);
}

static uint32_t millis(void)
{
    uint32_t m;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { m = ms_ticks; }
    return m;
}

/* ------------------------------ UART ------------------------------- */
static void uart_init(void)
{
    UCSR0A = (1 << U2X0);
    UBRR0  = 16;                           /* 115200 baud @ 16 MHz, U2X */
    UCSR0B = (1 << TXEN0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);/* 8N1                       */
}

static void uart_putc(char c)
{
    while (!(UCSR0A & (1 << UDRE0)));
    UDR0 = c;
}

static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }

static void uart_putf(float v, uint8_t prec)
{
    char buf[16];
    dtostrf(v, 1, prec, buf);
    uart_puts(buf);
}

/* ------------------------------ TWI -------------------------------- */
static void twi_init(void)
{
    TWSR = 0;                              /* prescaler 1               */
    TWBR = 12;                             /* (16M/400k - 16)/2 = 400 kHz */
    TWCR = (1 << TWEN);
}

static void twi_wait(void) { while (!(TWCR & (1 << TWINT))); }

static uint8_t twi_start(uint8_t addr_rw)
{
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
    twi_wait();
    uint8_t st = TWSR & 0xF8;
    if (st != 0x08 && st != 0x10) return 1;
    TWDR = addr_rw;
    TWCR = (1 << TWINT) | (1 << TWEN);
    twi_wait();
    st = TWSR & 0xF8;
    return (st != 0x18 && st != 0x40);     /* SLA+W ACK / SLA+R ACK     */
}

static void twi_stop(void)
{
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
    while (TWCR & (1 << TWSTO));
}

static uint8_t twi_write(uint8_t d)
{
    TWDR = d;
    TWCR = (1 << TWINT) | (1 << TWEN);
    twi_wait();
    return (TWSR & 0xF8) != 0x28;
}

static uint8_t twi_read(uint8_t ack)
{
    TWCR = (1 << TWINT) | (1 << TWEN) | (ack ? (1 << TWEA) : 0);
    twi_wait();
    return TWDR;
}

/* ----------------------------- MPU6050 ----------------------------- */
static uint8_t mpu_write(uint8_t reg, uint8_t val)
{
    uint8_t err = twi_start(MPU_ADDR << 1);
    if (!err) err = twi_write(reg);
    if (!err) err = twi_write(val);
    twi_stop();
    return err;
}

typedef struct { int16_t ax, ay, az, gx, gy, gz; } raw_t;

static uint8_t mpu_read(raw_t *r)
{
    uint8_t b[14];
    if (twi_start(MPU_ADDR << 1) || twi_write(0x3B)) { twi_stop(); return 1; }
    if (twi_start((MPU_ADDR << 1) | 1))             { twi_stop(); return 1; }
    for (uint8_t i = 0; i < 14; i++) b[i] = twi_read(i < 13);
    twi_stop();
    r->ax = (int16_t)((b[0]  << 8) | b[1]);
    r->ay = (int16_t)((b[2]  << 8) | b[3]);
    r->az = (int16_t)((b[4]  << 8) | b[5]);
    /* b[6..7] = temperature, not used */
    r->gx = (int16_t)((b[8]  << 8) | b[9]);
    r->gy = (int16_t)((b[10] << 8) | b[11]);
    r->gz = (int16_t)((b[12] << 8) | b[13]);
    return 0;
}

static uint8_t mpu_init(void)
{
    uint8_t err = 0;
    err |= mpu_write(0x6B, 0x01);          /* wake, clock = PLL gyro X  */
    _delay_ms(100);
    err |= mpu_write(0x19, 9);             /* 1 kHz / (1+9) = 100 Hz    */
    err |= mpu_write(0x1A, 0x03);          /* DLPF ~44 Hz               */
    err |= mpu_write(0x1B, 0x00);          /* gyro  +-250 dps           */
    err |= mpu_write(0x1C, 0x00);          /* accel +-2 g               */
    return err;
}

/* ------------------------------ servo ------------------------------ */
static void servo_init(void)
{
    DDRB  |= (1 << PB1);
    TCCR1A = (1 << COM1A1) | (1 << WGM11); /* fast PWM, TOP = ICR1      */
    TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);  /* /8 -> 0.5 us */
    ICR1   = 39999;                        /* 20 ms period              */
    OCR1A  = (uint16_t)(SERVO_CENTER_US * 2);
}

static void servo_set_deg(float deg)
{
    if (deg >  YAW_SERVO_LIMIT) deg =  YAW_SERVO_LIMIT;  /* hold at limit */
    if (deg < -YAW_SERVO_LIMIT) deg = -YAW_SERVO_LIMIT;
    float us = SERVO_CENTER_US + deg * SERVO_US_PER_DEG;
    OCR1A = (uint16_t)(us * 2.0f + 0.5f);
}

/* ------------------------------ D3 PWM ----------------------------- */
static void d3_init(void)
{
    DDRB  |= (1 << PB3);
    PORTB &= ~(1 << PB3);
    TCCR2A = (1 << WGM21) | (1 << WGM20);  /* fast PWM, TOP = 0xFF      */
    TCCR2B = (1 << CS22);                  /* /64 -> ~976 Hz            */
    OCR2A  = 0;
}

static void d3_set(uint8_t duty)
{
    if (duty == 0) {                       /* fast PWM can't do true 0 %, */
        TCCR2A &= ~((1 << COM2A1) | (1 << COM2A0)); /* so detach pin    */
        PORTB  &= ~(1 << PB3);
    } else {
        OCR2A   = duty;                    /* 255 = 100 % on            */
        TCCR2A |= (1 << COM2A1);           /* non-inverting             */
    }
}

static uint8_t d3_duty_from_ax(float ax_g)
{
    float a = fabsf(ax_g);
    if (a <= D3_LOW_G)  return 0;
    if (a >= D3_HIGH_G) return 255;
    return (uint8_t)((a - D3_LOW_G) / (D3_HIGH_G - D3_LOW_G) * 255.0f + 0.5f);
}

/* ------------------------------- main ------------------------------ */
int main(void)
{
    DDRB  |= (1 << PB5);                   /* LED L                     */
    PORTB &= ~(1 << PB5);

    timer0_init();
    uart_init();
    twi_init();
    servo_init();
    d3_init();
    sei();

    _delay_ms(100);
    if (mpu_init()) {
        uart_puts("MPU6050 not found\r\n");
        for (;;) { PORTB ^= (1 << PB5); _delay_ms(200); }  /* blink L */
    }

    /* ---- calibration (board must be still) ---- */
    uart_puts("Calibrating, keep still...\r\n");
    float gbx = 0, gby = 0, gbz = 0;
    raw_t r;
    for (uint16_t i = 0; i < CAL_SAMPLES; i++) {
        while (mpu_read(&r));
        gbx += r.gx; gby += r.gy; gbz += r.gz;
        _delay_ms(SAMPLE_MS);
    }
    gbx /= CAL_SAMPLES; gby /= CAL_SAMPLES; gbz /= CAL_SAMPLES;

    /* initial roll/pitch from accelerometer, yaw starts at 0 */
    mpu_read(&r);
    float ax = r.ax / ACC_LSB_PER_G, ay = r.ay / ACC_LSB_PER_G, az = r.az / ACC_LSB_PER_G;
    float roll  = atan2f(ay, az) * RAD2DEG;
    float pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG;
    float yaw   = 0.0f;

    float vel_x = 0.0f, dist_x = 0.0f;     /* m/s, m                    */
    uint8_t still = 0;

    uart_puts("Ready\r\n");

    uint32_t t_sample = millis(), t_print = t_sample, t_dist = t_sample;

    for (;;) {
        uint32_t now = millis();

        /* ===================== 100 Hz sensor loop ==================== */
        if ((uint32_t)(now - t_sample) >= SAMPLE_MS) {
            t_sample += SAMPLE_MS;
            if (mpu_read(&r)) continue;

            ax = r.ax / ACC_LSB_PER_G;
            ay = r.ay / ACC_LSB_PER_G;
            az = r.az / ACC_LSB_PER_G;
            float gx = (r.gx - gbx) / GYRO_LSB_PER_DPS;
            float gy = (r.gy - gby) / GYRO_LSB_PER_DPS;
            float gz = (r.gz - gbz) / GYRO_LSB_PER_DPS;

            /* roll / pitch: complementary filter (gyro + accel) */
            float acc_roll  = atan2f(ay, az) * RAD2DEG;
            float acc_pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG;
            roll  = ALPHA * (roll  + gx * DT) + (1.0f - ALPHA) * acc_roll;
            pitch = ALPHA * (pitch + gy * DT) + (1.0f - ALPHA) * acc_pitch;

            /* yaw: gyro Z integration (no magnetometer -> slow drift) */
            yaw += gz * DT;
            if (yaw >  180.0f) yaw -= 360.0f;
            if (yaw < -180.0f) yaw += 360.0f;

            /* servo replicates yaw, clamped to +-80 deg */
            servo_set_deg(yaw);

            /* LED L: yaw outside +-85 deg */
            if (fabsf(yaw) > YAW_LED_LIMIT) PORTB |=  (1 << PB5);
            else                            PORTB &= ~(1 << PB5);

            /* D3 brightness from X-axis acceleration */
            d3_set(d3_duty_from_ax(ax));

            /* distance along X: remove gravity using pitch, integrate twice */
            float lin_ax = ax + sinf(pitch / RAD2DEG);     /* g */
            if (fabsf(lin_ax) < ACC_DEADBAND_G) {
                lin_ax = 0.0f;
                if (still < 255) still++;
                if (still >= STILL_SAMPLES) vel_x = 0.0f;  /* zero-velocity update */
            } else {
                still = 0;
            }
            vel_x  += lin_ax * G_MS2 * DT;
            dist_x += vel_x * DT;
        }

        /* =================== screen output every 1.5 s =============== */
        if ((uint32_t)(now - t_print) >= PRINT_MS) {
            t_print += PRINT_MS;
            uart_puts("Roll=");   uart_putf(roll, 1);
            uart_puts(" Pitch="); uart_putf(pitch, 1);
            uart_puts(" Yaw=");   uart_putf(yaw, 1);
            uart_puts(" deg | Ax="); uart_putf(ax, 2);
            uart_puts(" Ay=");    uart_putf(ay, 2);
            uart_puts(" Az=");    uart_putf(az, 2);
            uart_puts(" g\r\n");
        }

        /* =================== distance to PC every 1 s ================ */
        if ((uint32_t)(now - t_dist) >= DIST_MS) {
            t_dist += DIST_MS;
            uart_puts("DIST_X=");
            uart_putf(dist_x, 3);
            uart_puts(" m\r\n");
        }
    }
}