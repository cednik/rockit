/*
 * rockit.c
 *
 * Created: 21.08.2025 11:23:32
 * Author : kubas
 */ 

/*
 * ATTINY25 – Motor PWM Control with Potentiometer & Button
 *
 * Zapojení:
 *  - Motor pøes N-MOSFET na OC0B (PB1)
 *  - Potenciometr støed na ADC2 (PB4), jeden konec na GND, druhý na PB0
 *  - Tlaèítko mezi GND a PB2 (INT0), paralelnì kondenzátor, bez hardwarového pull-up
 *
 * Kontrola spotøeby: vše v pøerušeních, mezi tím SLEEP (Power-down), PB3=1 pøi bìhu, 0 pøi spánku
 * Napájení: 3.3 V
 *
 * Fuse bity (doporuèené nastavení pro nízkou spotøebu, interní RC 1–8 MHz, vypnout BOD):
 *  - LOW:  0xE2 (CKDIV8=0, SUT=10, CKSEL=0010 – 8 MHz RC, dìlièka 8 => 1 MHz)
 *  - HIGH: 0xDF (BODLEVEL=111 – vypnutý BOD)
 *  - EXT:  0xFF (není potøeba mìnit)
 *
 * Poznámky:
 *  - PB0 mùže být AREF i výstup, pokud není aktivní digitální výstup pøi mìøení (zajistíme v kódu).
 *  - Pokud by byl problém, použijte Vcc jako referenci (nastavení v komentáøi u ADC init).
 *  - Èísla pinù odpovídají zadání a datasheetu ATTINY25.
 */

#include <avr/io.h>
#include <avr/interrupt.h>

#define POT_POWER_PIN  PB0      // potentiometer power
#define MOTOR_PIN      PB1      // OC0B
#define BUTTON_PIN     PB2      // INT0
#define RUN_MARK_PIN   PB3      // HI in interrupts, LOW during sleep
#define POT_ADC_CH     2        // ADC2 == PB4

#define INT0_LEVEL		0
#define INT0_TOGGLE		(1<<ISC00)
#define INT0_FALLING	(1<<ISC01)
#define INT0_RISING		((1<<ISC01) | (1<<ISC00))

#define ADC_CONGIG		((1<<ADEN) | (1<<ADIF) | (1<<ADPS2) | (1<<ADPS1) | (1<<ADPS0)) // prescaler 128 (F_ADC=7.8 kHz @1MHz)

typedef enum {
	STATE_OFF		= (1<<BODS) | (1<<SE) | SLEEP_MODE_PWR_DOWN	| INT0_LEVEL,
	STATE_START		= (1<<BODS) | (1<<SE) | SLEEP_MODE_IDLE		| INT0_RISING,
	STATE_RUNNING	= (1<<BODS) | (1<<SE) | SLEEP_MODE_IDLE		| INT0_FALLING,
	STATE_STOP		= (1<<BODS) | (1<<SE) | SLEEP_MODE_IDLE		| INT0_TOGGLE
} state_t;
volatile state_t state = STATE_OFF;

ISR(INT0_vect) {
	PORTB |= (1<<RUN_MARK_PIN);
	switch(state) {
	case STATE_OFF:
		state = STATE_START;
		PRR = (1<<PRUSI);
		GTCCR = (1<<PSR0) | (1<<PSR1);
		TCNT0 = 0;
		TCCR0A = (1<<COM0B1) // OC0B = non-inverting PWM
			   | (1<<WGM00); // Phase correct PWM
		TCCR0B = (1<<CS00); // prescaler 1: f_PWM = F_CPU/1/(2*256) ~ 2 kHz @ 1 MHz
		OCR0B = 128;
		TCNT1 = 0;
		TCCR1 = (1<<CS13) | (1<<CS10); // ~15 Hz @ 1 MHz with 256 prescaler
		TIFR = (1<<TOV1);
		TIMSK = (1<<TOIE1);
		ADMUX = (1<<ADLAR) | (POT_ADC_CH & 0x07);
		ADCSRA = ADC_CONGIG;
		break;
	case STATE_START:
		state = STATE_RUNNING;
		break;
	case STATE_RUNNING:
		state = STATE_STOP;
		break;
	case STATE_STOP:
		state = STATE_OFF;
		PORTB &= ~(1<<POT_POWER_PIN);
		TCCR0B = 0;
		TCCR0A = 0;
		TCCR1  = 0;
		ADCSRA = 0;
		PRR = (1<<PRTIM1) | (1<<PRTIM0) | (1<<PRUSI) | (1<<PRADC);
		break;
	}
	//PORTB = (PORTB & ~((1<<RUN_MARK_PIN) | (1<<TEST_PIN))) | ((state & ((1<<ISC01) | (1<<ISC00))) << RUN_MARK_PIN);
	MCUCR = state & ((1<<ISC01) | (1<<ISC00));
	GIFR = (1<<INTF0);
}

ISR(TIMER1_OVF_vect) {
	PORTB |= (1<<RUN_MARK_PIN) | (1<<POT_POWER_PIN);
	ADCSRA = ADC_CONGIG | (1<<ADIE) | (1<<ADSC);
}

ISR(ADC_vect) {
	PORTB = (PORTB & ~(1<<POT_POWER_PIN)) | (1<<RUN_MARK_PIN);
	OCR0B = ADCH;
	ADCSRA = ADC_CONGIG;
}

int main(void) {
	PORTB = (1<<BUTTON_PIN) | (1<<RUN_MARK_PIN);
	//PORTB = (PORTB & ~((1<<RUN_MARK_PIN) | (1<<TEST_PIN))) | ((state & ((1<<ISC01) | (1<<ISC00))) << RUN_MARK_PIN);
	DDRB = (1<<MOTOR_PIN) | (1<<POT_POWER_PIN) | (1<<RUN_MARK_PIN);
	DIDR0 = (1<<ADC2D);
	PRR = (1<<PRTIM1) | (1<<PRTIM0) | (1<<PRUSI) | (1<<PRADC);
	ACSR = (1<<ADC);
	while((PINB & (1<<BUTTON_PIN)) == 0); // charge debouncing capacitor
	GIFR = (1<<INTF0);
	GIMSK = (1<<INT0);
	for(;;) {
		cli();
		PORTB &= ~(1<<RUN_MARK_PIN);
		MCUCR = (1<<BODS) | (1<<BODSE);
		MCUCR = state;
		sei();
		__asm__ __volatile__ ( "sleep" "\n\t" :: );
		MCUCR = state & ~(1<<SE);
	}
	return 0;
}
