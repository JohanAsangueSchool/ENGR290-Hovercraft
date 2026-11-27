// ENGR 290
// Technical Assignment 1


#include <avr/io.h>
#include <util/delay.h>

// Infrared sensor (IRS) channel (P5 = 6, P8 = 0, P16 = 1, P14 = 2; Change accordingly)
#define IRS_CHANNEL 0

// Ultrasonic sensor (USS) pins
#define USS_TRIG PB4
#define USS_ECHO PB0

// Timeout
#define USS_TIMEOUT 10000    // Ticks, each tick is 4 microseconds -> 40 milliseconds

// Initialize board pins
void board_init(void) {
    // Port B
    DDRB = (1 << PB3) | (1 << PB2) | (1 << PB1);
    PORTB = (1 << PB5) | (1 << PB4) | (1 << PB3) | (1 << PB0);

    // Port C
    DDRC = 0;
    PORTC = (1  << PC4) | (1 << PC5);
    DIDR0 = (1 << ADC3D) | (1 << ADC2D) | (1 << ADC1D) | (1 << ADC0D);

    // Port D
    DDRD = (1 << PD7) | (1 << PD6) | (1 << PD5) | (1 << PD4) | (1 << PD1);
    PORTD = (1 << PD3) | (1 << PD2) | (1 << PD1);
}

// Read from infrared sensor
uint16_t read_irs(void) {
    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC));
    return ADC;     // Between 0 and 1023, higher = closer
}

// Initialize ADC for infrared sensor
void init_irs(void) {
    ADMUX = IRS_CHANNEL;
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
    read_irs();     // Ignore first reading
}

// Read from ultrasonic sensor
uint16_t read_uss(void) {
    PORTB |= (1 << USS_TRIG);
    _delay_us(10);
    PORTB &= ~(1 << USS_TRIG);

    TCNT1 = 0;
    while (!(PINB & (1 << USS_ECHO))) {
        if (TCNT1 > USS_TIMEOUT) {
            return 0;
        }
    }

    TCNT1 = 0;
    while (PINB & (1 << USS_ECHO)) {
        if (TCNT1 > USS_TIMEOUT) {
            return 0;
        }
    }

    return TCNT1;   // Echo in ticks (1 tick = 4 microseconds)
}

// Initialize pins and timer for ultrasonic sensor
void init_uss(void) {
    DDRB |= (1 << USS_TRIG);
    PORTB &= ~(1 << USS_TRIG);
    DDRB &= ~(1 << USS_ECHO);
    PORTB &= ~(1 << USS_ECHO);
    TCCR1A = 0;
    TCCR1B = (1 << CS11) | (1 << CS10);
}

int main() {
    board_init();
    init_irs();
    init_uss();

    while (1) {
        // Read sensors
        uint16_t ir_value = read_irs();
        uint16_t uss_value = read_uss();
        (void)ir_value;
        (void)uss_value;

        _delay_ms(100);     // Delay between readings
    }
}