/*
 * FourBasicMotorController.c
 *
 * Created: 4/22/2025 10:07:47 AM
 * Modified: 4/25/2025  by Sean
 */

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>
#include <avr/interrupt.h>

// Pin masks
#define PWM_MASK           _BV(PB3)
#define FORWARD_MASK_PORTB (_BV(PB5) | _BV(PB0))
#define FORWARD_MASK_PORTD (_BV(PD6) | _BV(PD2) | _BV(PD5))  // PD5 = forward LED
#define REVERSE_MASK_PORTB (_BV(PB4) | _BV(PB1))
#define REVERSE_MASK_PORTD (_BV(PD7) | _BV(PD4) | _BV(PD3))  // PD3 = reverse LED
#define POWER_PIN_MASK     _BV(PB2)

// PWM duty levels
#define FULL_DUTY   255
#define HALF_DUTY   3 * (FULL_DUTY/4)

volatile uint8_t direction = 1;  // 1 = forward, 0 = reverse
volatile uint8_t state     = 0;  // 0=F100,1=F75,2=R100,3=R75

// Turn on the correct motor pins & LEDs (PWM pin is hardware-driven)
static void update_outputs(void) {
	if (!(PINB & POWER_PIN_MASK)) {
		// PB2 is LOW ? button pressed ? motors ON
		if (direction) {
			PORTB |=  FORWARD_MASK_PORTB;
			PORTD |=  FORWARD_MASK_PORTD;
			PORTB &= ~REVERSE_MASK_PORTB;
			PORTD &= ~REVERSE_MASK_PORTD;
			} else {
			PORTB |=  REVERSE_MASK_PORTB;
			PORTD |=  REVERSE_MASK_PORTD;
			PORTB &= ~FORWARD_MASK_PORTB;
			PORTD &= ~FORWARD_MASK_PORTD;
		}
		PORTB |= PWM_MASK;  // make sure PWM output is enabled
		} else {
		// PB2 is HIGH ? button released ? motors OFF
		PORTB &= ~(FORWARD_MASK_PORTB | REVERSE_MASK_PORTB | PWM_MASK);
		PORTD &= ~(FORWARD_MASK_PORTD | REVERSE_MASK_PORTD);
	}
}


// Fires every 3 seconds, steps through the 4?step sequence
ISR(TIMER1_COMPA_vect) {
    state = (state + 1) & 0x03;  // wrap 0?1?2?3?0
    switch (state) {
      case 0:  direction = 1; OCR2A = FULL_DUTY; break;  // forward @100%
      case 1:  direction = 1; OCR2A = HALF_DUTY; break;  // forward @50%
      case 2:  direction = 0; OCR2A = FULL_DUTY; break;  // reverse @100%
      default: direction = 0; OCR2A = HALF_DUTY; break;  // reverse @50%
    }
    update_outputs();
}

// On power?button press, reset to the first step immediately
ISR(PCINT0_vect) {
	if (!(PINB & POWER_PIN_MASK)) {
		// PB2 just went LOW ? reset to first step
		state     = 0;
		direction = 1;
		OCR2A     = FULL_DUTY;
	}
	update_outputs();
}


int main(void) {
    // Configure I/O
    DDRB |=  (PWM_MASK | FORWARD_MASK_PORTB | REVERSE_MASK_PORTB);
    DDRD |=  (FORWARD_MASK_PORTD | REVERSE_MASK_PORTD);
    DDRB &= ~POWER_PIN_MASK;               // PB2 = input button
	PORTB |= POWER_PIN_MASK;			   // enable internal pull-up
	
	// Clear all outputs to start off
    PORTB &= ~(PWM_MASK | FORWARD_MASK_PORTB | REVERSE_MASK_PORTB);
    PORTD &= ~(FORWARD_MASK_PORTD | REVERSE_MASK_PORTD);

    // --- Timer2 @ PB3 = OC2A: Fast PWM, non-inverting, no prescale ---
    TCCR2A  = (1 << COM2A1) | (1 << WGM21) | (1 << WGM20);
    TCCR2B  = (1 << CS20);
    OCR2A   = 0;  // start off

    // --- Timer1 CTC mode, prescaler=1024, compare = 3 seconds ---
    TCCR1B |= (1 << WGM12); 
    OCR1A   = 3 * (F_CPU / 1024UL) - 1;   
    TCCR1B |= (1 << CS12) | (1 << CS10);
    TIMSK1 |= (1 << OCIE1A);

    // --- Pin?change interrupt on PB2 (PCINT2) ---
    PCICR  |= (1 << PCIE0);
    PCMSK0 |= (1 << PCINT2);

    sei();  // global interrupts

    // Initialize first state & outputs
    state     = 0;
    direction = 1;
    OCR2A     = FULL_DUTY;
    update_outputs();

    // All the work now happens in ISRs
    while (1) { }
    return 0;
}
