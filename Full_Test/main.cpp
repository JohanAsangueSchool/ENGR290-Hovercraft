#define F_CPU 16000000UL

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>

/* =========================================================
   PIN CONFIGURATION
   ========================================================= */

#define IR_ADC_CHANNEL       0       // PC0 / ADC0
#define SERVO_PIN            PB1     // OC1A
#define LIFT_FAN_PIN         PD4
#define THRUST_FAN_PIN       PD6     // OC0A

/* =========================================================
   SERVO CONFIGURATION
   ========================================================= */

#define SERVO_MIN_US         600U
#define SERVO_MAX_US         2400U

#define SERVO_LEFT_DEG       0U
#define SERVO_CENTER_DEG     90U
#define SERVO_RIGHT_DEG      180U

#define SERVO_SETTLE_MS      130U

/* =========================================================
   NAVIGATION CONFIGURATION
   ========================================================= */

#define CLEARING_DISTANCE_MM    450U
#define MIN_ESCAPE_DISTANCE_MM  250U

#define SCAN_STEP_DEG           10U
#define SCAN_SETTLE_MS          130U

#define LIFT_OFF_PAUSE_MS       180U
#define LIFT_RESTART_MS         350U

/* =========================================================
   FAN PWM CONFIGURATION
   ========================================================= */

#define THRUST_STOP_PWM      0U
#define THRUST_SCAN_PWM      0U
#define THRUST_TURN_PWM      110U
#define THRUST_CRUISE_PWM    170U

/* =========================================================
   IR SENSOR CONFIGURATION
   GP2Y0A21YK0F / GP2Y0A21-style calibration placeholders.
   Calibrate these values using your actual sensor.
   ========================================================= */

#define IR_ADC_AT_100_MM    540U
#define IR_ADC_AT_150_MM    380U
#define IR_ADC_AT_250_MM    240U
#define IR_ADC_AT_400_MM    155U
#define IR_ADC_AT_600_MM    105U

#define IR_NEAR_MM          100U
#define IR_FAR_MM           800U

#define IR_SAMPLES          9U
#define IR_ADC_VALID_MIN    35U
#define IR_ADC_VALID_MAX    1000U

/* =========================================================
   UART CONFIGURATION
   ========================================================= */

#define UART_BAUD           9600UL
#define UBRR_VALUE          ((F_CPU / (16UL * UART_BAUD)) - 1UL)

/* =========================================================
   GLOBAL VARIABLES
   ========================================================= */

uint16_t ir_front_adc = 0;
uint16_t ir_front_mm = 0;

uint16_t best_clearance_mm = 0;
uint8_t best_angle_deg = SERVO_CENTER_DEG;

uint8_t current_servo_angle = SERVO_CENTER_DEG;

/* =========================================================
   UART FUNCTIONS
   ========================================================= */

void USART_Init(void)
{
    UBRR0H = (uint8_t)(UBRR_VALUE >> 8);
    UBRR0L = (uint8_t)UBRR_VALUE;

    UCSR0B = (1 << TXEN0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

void USART_SendChar(char data)
{
    while (!(UCSR0A & (1 << UDRE0)))
    {
    }

    UDR0 = data;
}

void USART_SendString(const char *str)
{
    while (*str)
    {
        USART_SendChar(*str++);
    }
}

void USART_SendNumber(uint16_t number)
{
    char buffer[8];

    snprintf(buffer, sizeof(buffer), "%u", number);
    USART_SendString(buffer);
}

void PrintStatus(uint8_t angle, uint16_t clearance)
{
    USART_SendString("Angle: ");
    USART_SendNumber(angle);

    USART_SendString(" deg | Clearance: ");
    USART_SendNumber(clearance);

    USART_SendString(" mm\r\n");
}

/* =========================================================
   ADC FUNCTIONS
   ========================================================= */

void ADC_Init(void)
{
    ADMUX = (1 << REFS0);

    ADCSRA =
        (1 << ADEN)  |
        (1 << ADPS2) |
        (1 << ADPS1) |
        (1 << ADPS0);
}

uint16_t ADC_Read(uint8_t channel)
{
    ADMUX = (ADMUX & 0xF0) | (channel & 0x0F);

    ADCSRA |= (1 << ADSC);

    while (ADCSRA & (1 << ADSC))
    {
    }

    return ADC;
}

/* =========================================================
   MEDIAN FILTER
   ========================================================= */

void SortSamples(uint16_t *values, uint8_t count)
{
    for (uint8_t i = 0; i < count - 1; i++)
    {
        for (uint8_t j = 0; j < count - i - 1; j++)
        {
            if (values[j] > values[j + 1])
            {
                uint16_t temp = values[j];

                values[j] = values[j + 1];
                values[j + 1] = temp;
            }
        }
    }
}

uint16_t ADC_ReadMedian(uint8_t channel)
{
    uint16_t samples[IR_SAMPLES];

    for (uint8_t i = 0; i < IR_SAMPLES; i++)
    {
        samples[i] = ADC_Read(channel);
        _delay_ms(3);
    }

    SortSamples(samples, IR_SAMPLES);

    return samples[IR_SAMPLES / 2];
}

/* =========================================================
   IR ADC TO DISTANCE CONVERSION
   Piecewise linear interpolation.
   ========================================================= */

uint16_t InterpolateDistance(
    uint16_t adc,
    uint16_t adc1,
    uint16_t mm1,
    uint16_t adc2,
    uint16_t mm2)
{
    if (adc1 == adc2)
    {
        return mm1;
    }

    int32_t result =
        (int32_t)mm1 +
        ((int32_t)adc - (int32_t)adc1) *
        ((int32_t)mm2 - (int32_t)mm1) /
        ((int32_t)adc2 - (int32_t)adc1);

    if (result < IR_NEAR_MM)
    {
        result = IR_NEAR_MM;
    }

    if (result > IR_FAR_MM)
    {
        result = IR_FAR_MM;
    }

    return (uint16_t)result;
}

uint16_t IR_ADC_ToMM(uint16_t adc)
{
    if (adc < IR_ADC_VALID_MIN || adc > IR_ADC_VALID_MAX)
    {
        return 0;
    }

    if (adc >= IR_ADC_AT_100_MM)
    {
        return IR_NEAR_MM;
    }

    if (adc >= IR_ADC_AT_150_MM)
    {
        return InterpolateDistance(
            adc,
            IR_ADC_AT_100_MM, 100,
            IR_ADC_AT_150_MM, 150
        );
    }

    if (adc >= IR_ADC_AT_250_MM)
    {
        return InterpolateDistance(
            adc,
            IR_ADC_AT_150_MM, 150,
            IR_ADC_AT_250_MM, 250
        );
    }

    if (adc >= IR_ADC_AT_400_MM)
    {
        return InterpolateDistance(
            adc,
            IR_ADC_AT_250_MM, 250,
            IR_ADC_AT_400_MM, 400
        );
    }

    if (adc >= IR_ADC_AT_600_MM)
    {
        return InterpolateDistance(
            adc,
            IR_ADC_AT_400_MM, 400,
            IR_ADC_AT_600_MM, 600
        );
    }

    return IR_FAR_MM;
}

/* =========================================================
   SERVO FUNCTIONS
   Timer1 Fast PWM, 50 Hz
   ========================================================= */

void Servo_Init(void)
{
    DDRB |= (1 << SERVO_PIN);

    TCCR1A =
        (1 << COM1A1) |
        (1 << WGM11);

    TCCR1B =
        (1 << WGM13) |
        (1 << WGM12) |
        (1 << CS11);

    ICR1 = 39999;
}

uint16_t Servo_AngleToPulse(uint8_t angle)
{
    if (angle > 180U)
    {
        angle = 180U;
    }

    return SERVO_MIN_US +
        ((uint32_t)angle *
        (SERVO_MAX_US - SERVO_MIN_US)) / 180U;
}

void Servo_SetAngle(uint8_t angle)
{
    uint16_t pulse_us = Servo_AngleToPulse(angle);

    OCR1A = pulse_us * 2U;

    current_servo_angle = angle;
}

void Servo_PointAndSettle(uint8_t angle)
{
    Servo_SetAngle(angle);
    _delay_ms(SERVO_SETTLE_MS);
}

/* =========================================================
   FAN FUNCTIONS
   ========================================================= */

void Fans_Init(void)
{
    DDRD |= (1 << LIFT_FAN_PIN);
    DDRD |= (1 << THRUST_FAN_PIN);

    // Timer0 Fast PWM, non-inverting OC0A.
    TCCR0A =
        (1 << COM0A1) |
        (1 << WGM01)  |
        (1 << WGM00);

    TCCR0B =
        (1 << CS01) |
        (1 << CS00);

    OCR0A = THRUST_STOP_PWM;

    // Assumes HIGH = lift ON.
    PORTD |= (1 << LIFT_FAN_PIN);
}

void Thrust_SetPWM(uint8_t pwm)
{
    OCR0A = pwm;
}

void LiftFan_On(void)
{
    PORTD |= (1 << LIFT_FAN_PIN);
}

void LiftFan_Off(void)
{
    PORTD &= ~(1 << LIFT_FAN_PIN);
}

/* =========================================================
   SENSOR READING AT SERVO ANGLE
   ========================================================= */

uint16_t ReadDistanceAtAngle(uint8_t angle)
{
    Servo_SetAngle(angle);
    _delay_ms(SCAN_SETTLE_MS);

    uint16_t adc = ADC_ReadMedian(IR_ADC_CHANNEL);

    uint16_t distance = IR_ADC_ToMM(adc);

    return distance;
}

/* =========================================================
   READ FORWARD CLEARANCE
   ========================================================= */

uint16_t ReadForwardDistance(void)
{
    Servo_PointAndSettle(SERVO_CENTER_DEG);

    ir_front_adc = ADC_ReadMedian(IR_ADC_CHANNEL);

    ir_front_mm = IR_ADC_ToMM(ir_front_adc);

    return ir_front_mm;
}

/* =========================================================
   STOP BEFORE SCANNING
   ========================================================= */

void StopForScan(void)
{
    // Stop horizontal movement first.
    Thrust_SetPWM(THRUST_STOP_PWM);

    _delay_ms(100);

    // Temporarily disable lift to reduce drift.
    // WARNING: The craft may drop when lift is disabled.
    LiftFan_Off();

    _delay_ms(LIFT_OFF_PAUSE_MS);

    // Restart lift before moving again.
    LiftFan_On();

    _delay_ms(LIFT_RESTART_MS);
}

/* =========================================================
   FULL 0 TO 180 DEGREE SCAN
   ========================================================= */

void FindMostOpenDirection(void)
{
    best_clearance_mm = 0;
    best_angle_deg = SERVO_CENTER_DEG;

    USART_SendString("\r\nStarting full scan...\r\n");

    Thrust_SetPWM(THRUST_SCAN_PWM);

    /*
       19 positions:
       0, 10, 20 ... 170, 180 degrees.

       Using an index avoids uint8_t overflow.
    */

    for (uint8_t i = 0; i <= 18; i++)
    {
        uint8_t angle = i * SCAN_STEP_DEG;

        uint16_t clearance = ReadDistanceAtAngle(angle);

        PrintStatus(angle, clearance);

        /*
           Select the direction with the largest clearance.
           If two readings tie, prefer the one closer to
           straight ahead.
        */

        if (clearance > best_clearance_mm)
        {
            best_clearance_mm = clearance;
            best_angle_deg = angle;
        }
        else if (clearance == best_clearance_mm)
        {
            int16_t old_error =
                (int16_t)best_angle_deg - 90;

            int16_t new_error =
                (int16_t)angle - 90;

            if (new_error < 0)
            {
                new_error = -new_error;
            }

            if (old_error < 0)
            {
                old_error = -old_error;
            }

            if (new_error < old_error)
            {
                best_angle_deg = angle;
            }
        }
    }

    USART_SendString("Scan complete.\r\n");

    USART_SendString("Best angle: ");
    USART_SendNumber(best_angle_deg);

    USART_SendString(" deg | Best clearance: ");
    USART_SendNumber(best_clearance_mm);

    USART_SendString(" mm\r\n");
}

/* =========================================================
   NAVIGATION STEP
   ========================================================= */

void NavigationStep(void)
{
    /*
       Default behavior:
       Point forward and check the path.
    */

    uint16_t front_distance = ReadForwardDistance();

    USART_SendString("\r\nFront clearance: ");
    USART_SendNumber(front_distance);
    USART_SendString(" mm\r\n");

    /*
       If the front is clear, continue forward.
    */

    if (front_distance >= CLEARING_DISTANCE_MM)
    {
        Servo_SetAngle(SERVO_CENTER_DEG);

        Thrust_SetPWM(THRUST_CRUISE_PWM);

        USART_SendString("Path clear: moving forward.\r\n");

        return;
    }

    /*
       Obstacle detected:
       Stop thrust, briefly interrupt lift, then scan.
    */

    USART_SendString("Obstacle detected. Stopping.\r\n");

    StopForScan();

    FindMostOpenDirection();

    /*
       Do not move if no scanned direction has enough
       measured clearance.
    */

    if (best_clearance_mm < MIN_ESCAPE_DISTANCE_MM)
    {
        Thrust_SetPWM(THRUST_STOP_PWM);

        Servo_SetAngle(SERVO_CENTER_DEG);

        USART_SendString(
            "No sufficiently clear direction. Remaining stopped.\r\n"
        );

        return;
    }

    /*
       Point the fan toward the most open direction.
    */

    Servo_PointAndSettle(best_angle_deg);

    USART_SendString("Moving toward best direction.\r\n");

    Thrust_SetPWM(THRUST_TURN_PWM);
}

/* =========================================================
   MAIN
   ========================================================= */

int main(void)
{
    cli();

    USART_Init();
    ADC_Init();
    Servo_Init();
    Fans_Init();

    sei();

    USART_SendString("\r\nAutonomous Hovercraft Started\r\n");

    // Start with thrust stopped.
    Thrust_SetPWM(THRUST_STOP_PWM);

    // Center the steering servo.
    Servo_PointAndSettle(SERVO_CENTER_DEG);

    // Start lift fan.
    LiftFan_On();

    _delay_ms(500);

    while (1)
    {
        NavigationStep();

        // Short pause before the next navigation decision.
        _delay_ms(45);
    }

    return 0;
}