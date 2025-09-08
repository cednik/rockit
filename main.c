/*
 * rockit.c
 *
 * Created: 21.08.2025 11:23:32
 * Author : kubas
 */ 

#include <avr/io.h>
#include <avr/interrupt.h>
#include <stddef.h>

#define POT_POWER_PIN  PB0      // potentiometer power
#define MOTOR_PIN      PB1      // OC0B
#define BUTTON_PIN     PB2      // INT0
#define RUN_MARK_PIN   PB3      // HI in interrupts, LOW during sleep
#define POT_ADC_CH     2        // ADC2 == PB4

#define INT0_LEVEL		0
#define INT0_TOGGLE		(1<<ISC00)
#define INT0_FALLING	(1<<ISC01)
#define INT0_RISING		((1<<ISC01) | (1<<ISC00))

#define SLEEP_IDLE		((1<<BODS) | (1<<SE) | SLEEP_MODE_IDLE		| INT0_TOGGLE)
#define SLEEP_DEEP		((1<<BODS) | (1<<SE) | SLEEP_MODE_PWR_DOWN	| INT0_LEVEL )

#define ADC_CONGIG		((1<<ADEN) | (1<<ADIF) | (1<<ADPS2) | (1<<ADPS1) | (1<<ADPS0)) // prescaler 128 (F_ADC=7.8 kHz @1MHz)

#define DEBOUNCE_TIME	3 // 50 ms period

volatile uint8_t sleep_mode = SLEEP_DEEP;
volatile uint8_t debounce_time = 0;

void start_pll(void);

void (*on_push    )(void   ) = start_pll;
void (*on_release )(void   ) = NULL;
void (*on_debounce)(void   ) = NULL;
void (*on_adc     )(uint8_t) = NULL;
void (*periodic   )(void   ) = NULL;

void sleep(void) {
	sleep_mode = SLEEP_DEEP;
	TCCR0B = 0;
	TCCR0A = 0;
	TIMSK = 0;
	TIFR = (1<<OCF0A);
	PRR = (1<<PRTIM1) | (1<<PRTIM0) | (1<<PRUSI) | (1<<PRADC);
	on_push			= start_pll;
	on_release		= NULL;
	on_debounce		= NULL;
	on_adc			= NULL;
	periodic		= NULL;
}

void stop(void) {
	TCCR1  = 0;
	PLLCSR = 0;
	ADCSRA = 0;
	PRR = (1<<PRTIM1) | (1<<PRUSI) | (1<<PRADC);
	on_debounce = sleep;
}

void pushed(void) {
	on_release = stop;
}

void update_pwm(uint8_t v) {
	PORTB &= ~(1<<POT_POWER_PIN);
	OCR1A = v;
}

void measure_pwm(void) {
	PORTB |= (1<<POT_POWER_PIN);
	on_adc = update_pwm;
	ADCSRA = ADC_CONGIG | (1<<ADIE) | (1<<ADSC);
}

void start_pwm(void) {
	if ((PLLCSR & (1<<PLOCK)) != 0) {
		PLLCSR = (1<<PLLE) | (1<<PCKE) | (1<<LSM);
		TCNT1 = 0;
		OCR1A = 0;
		OCR1C = 0xFF;
		TCCR1 = (1<<PWM1A) | (1<<COM1A1) | (1<<CS10); // prescaler 1: f_PWM = F_CPU*4/(256) = 32.25 kHz @ 2 MHz
		ADMUX = (1<<ADLAR) | (POT_ADC_CH & 0x07);
		ADCSRA = ADC_CONGIG;
		periodic = measure_pwm;
		on_push = pushed;
	}
}

void start_pll(void) {
	PLLCSR = (1<<PLLE);
	on_push = NULL;
	periodic = start_pwm;
}

inline void mcu_wakeup(void) {
	MCUCR = SLEEP_IDLE & ~(1<<SE);
	PORTB |= (1<<RUN_MARK_PIN);
}

ISR(INT0_vect) {
	mcu_wakeup();
	if (sleep_mode == SLEEP_DEEP) {
		sleep_mode = SLEEP_IDLE;
		// start main timer
		PRR = (1<<PRUSI);
		GTCCR = (1<<PSR0) | (1<<PSR1);
		TCNT0 = 0;
		OCR0A = 98; // ~ 20 Hz
		TCCR0A = (1<<WGM01); // CTC
		TCCR0B = (1<<CS02) | (1<<CS00);
		TIFR = (1<<OCF0A);
		TIMSK = (1<<OCIE0A);
		GIFR = (1<<INTF0);
		on_push();
	} else { // SLEEP_IDLE
		if (debounce_time == 0) {
			if ((PINB & (1<<BUTTON_PIN)) == 0) {
				if (on_push)
					on_push();
				} else {
				if (on_release)
					on_release();
			}
		}
	}
	debounce_time = DEBOUNCE_TIME;
}

ISR(TIMER0_COMPA_vect) {
	mcu_wakeup();
	if (debounce_time != 0) {
		if (--debounce_time == 0 && on_debounce)
			on_debounce();
	}
	if (periodic)
		periodic();	
}

ISR(ADC_vect) {
	mcu_wakeup();
	uint8_t v = ADCH;
	ADCSRA = ADC_CONGIG;
	if (on_adc)
		on_adc(v);
}

int main(void) {
	PORTB = (1<<BUTTON_PIN) | (1<<RUN_MARK_PIN);
	//PORTB = (PORTB & ~((1<<RUN_MARK_PIN) | (1<<TEST_PIN))) | ((state & ((1<<ISC01) | (1<<ISC00))) << RUN_MARK_PIN);
	DDRB = (1<<MOTOR_PIN) | (1<<POT_POWER_PIN) | (1<<RUN_MARK_PIN);
	DIDR0 = (1<<ADC2D);
	PRR = (1<<PRTIM1) | (1<<PRTIM0) | (1<<PRUSI) | (1<<PRADC);
	ACSR = (1<<ADC);
	CLKPR = (1<<CLKPCE);
	CLKPR = (1<<CLKPS1); // switch to 2 MHz
	while((PINB & (1<<BUTTON_PIN)) == 0); // charge debouncing capacitor
	GIFR = (1<<INTF0);
	GIMSK = (1<<INT0);
	for(;;) {
		cli();
		PORTB &= ~(1<<RUN_MARK_PIN);
		MCUCR = (1<<BODS) | (1<<BODSE);
		MCUCR = sleep_mode;
		sei();
		__asm__ __volatile__ ( "sleep" "\n\t" :: );
	}
	return 0;
}
