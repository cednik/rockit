/*
 * ATTINY25 – Motor PWM Control with Potentiometer & Button
 *
 * Zapojení:
 *  - Motor přes N-MOSFET na OC0B (PB1)
 *  - Potenciometr střed na ADC2 (PB4), jeden konec na GND, druhý na PB0
 *  - Tlačítko mezi GND a PB2 (INT0), paralelně kondenzátor, bez hardwarového pull-up
 *
 * Kontrola spotřeby: vše v přerušeních, mezi tím SLEEP (Power-down), PB3=1 při běhu, 0 při spánku
 * Napájení: 3.3 V
 *
 * Fuse bity (doporučené nastavení pro nízkou spotřebu, interní RC 1–8 MHz, vypnout BOD):
 *  - LOW:  0xE2 (CKDIV8=0, SUT=10, CKSEL=0010 – 8 MHz RC, dělička 8 => 1 MHz)
 *  - HIGH: 0xDF (BODLEVEL=111 – vypnutý BOD)
 *  - EXT:  0xFF (není potřeba měnit)
 *
 * Poznámky:
 *  - PB0 může být AREF i výstup, pokud není aktivní digitální výstup při měření (zajistíme v kódu).
 *  - Pokud by byl problém, použijte Vcc jako referenci (nastavení v komentáři u ADC init).
 *  - Čísla pinů odpovídají zadání a datasheetu ATTINY25.
 */

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/sleep.h>
#include <avr/power.h>
#include <util/delay.h>
#include <stdbool.h>

// --- Makra pro piny ---
#define MOTOR_PORT     PORTB
#define MOTOR_DDR      DDRB
#define MOTOR_PIN      PB1      // OC0B

#define BUTTON_PORT    PORTB
#define BUTTON_DDR     DDRB
#define BUTTON_PIN     PB2      // INT0

#define POT_ADC_CH     2        // ADC2 == PB4
#define POT_POWER_PORT PORTB
#define POT_POWER_DDR  DDRB
#define POT_POWER_PIN  PB0      // napájení odporové dráhy potenciometru

#define RUN_MARK_PORT  PORTB
#define RUN_MARK_DDR   DDRB
#define RUN_MARK_PIN   PB3      // "běžíme" indikace

// --- Stav ---
volatile bool motor_on = false;
volatile uint8_t pwm_value = 0;

// --- Protokol: 50 Hz měření, tedy každých 20 ms ---
// (ale požadavek je cca 20 Hz, takže Timer0 Compare Match na 20 ms)
#define PWM_TOP        255      // 8bit PWM
#define ADC_MAX        1023
#define TIMER0_FREQ_HZ 20

void peripherals_off(void) {
    // Vypnout nepotřebné periferie pro úsporu
    power_twi_disable();
    power_timer1_disable();
    power_usart_disable();
    power_usi_disable();
    // Timer0 a ADC necháváme zapnuté pouze pokud motor běží
    if (!motor_on) {
        power_timer0_disable();
        power_adc_disable();
    }
}

void peripherals_on(void) {
    power_timer0_enable();
    power_adc_enable();
}

void set_sleep(bool running) {
    if (running) {
        RUN_MARK_PORT |= (1 << RUN_MARK_PIN);    // PB3 = 1 – běžíme
    } else {
        RUN_MARK_PORT &= ~(1 << RUN_MARK_PIN);   // PB3 = 0 – spíme
    }
}

// --- Inicializace ---
void io_init(void) {
    // MOTOR: PB1 jako výstup (PWM)
    MOTOR_DDR |= (1 << MOTOR_PIN);
    // PB1 = 0 (motor vypnutý)
    MOTOR_PORT &= ~(1 << MOTOR_PIN);

    // PB3 jako výstup (indikátor běhu)
    RUN_MARK_DDR |= (1 << RUN_MARK_PIN);
    set_sleep(false);

    // PB0: defaultně vstup (kvůli referenci AREF), výstup jen při napájení potenciometru
    POT_POWER_DDR &= ~(1 << POT_POWER_PIN);
    POT_POWER_PORT &= ~(1 << POT_POWER_PIN);

    // Tlačítko: PB2 vstup, zapnout softwarový pull-up
    BUTTON_DDR &= ~(1 << BUTTON_PIN);
    BUTTON_PORT |= (1 << BUTTON_PIN); // softwarový pull-up (nutný!)

    // PB4 (ADC2): vstup
    DDRB &= ~(1 << PB4);

    // Ostatní piny lze nechat v defaultu nebo dát na vstup bez pull-up pro úsporu
}

// --- PWM (motor) ---
void pwm_init(void) {
    // Timer0: Fast PWM, výstup OC0B (PB1)
    TCCR0A =
        (1 << COM0B1) | // OC0B = non-inverting PWM
        (1 << WGM00) | (1 << WGM01); // Fast PWM
    TCCR0B =
        (1 << CS01); // prescaler 8: f_PWM = F_CPU/8/256 ~ 500 Hz @ 1 MHz
    OCR0B = 0; // výchozí výkon 0
}

void pwm_set(uint8_t duty) {
    OCR0B = duty;
}

void pwm_off(void) {
    OCR0B = 0;
}

// --- ADC ---
void adc_init(void) {
    // ADC: AVcc nebo PB0 jako AREF (viz datasheet)
    // Pokud PB0 není výstup a je na VCC, lze ho použít jako externí referenci
    // ADMUX nastavení:
    //  - REFS1:0 = 00: Vcc jako reference
    //  - MUX1:0 = 10: ADC2 (PB4)
    ADMUX =
        (0 << REFS1) | (0 << REFS0) | // Vcc jako ref (případně použít PB0, pokud je to možné)
        (POT_ADC_CH & 0x07);
    ADCSRA =
        (1 << ADEN)  | // povolit ADC
        (1 << ADIE)  | // povolit interrupt
        (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0); // prescaler 128 (F_ADC=7.8 kHz @1MHz)
}

void adc_start(void) {
    ADCSRA |= (1 << ADSC);
}

// --- TIMER0 pro periodické spouštění ADC ---
void timer0_init(void) {
    // Timer0 už je nastaven pro PWM, použijeme Compare Match A na 20ms periodu (20Hz)
    // 1 MHz / 8 = 125 kHz, 125000 / 256 = 488 Hz (PWM), takže použijeme jiný timer pro časování ADC
    // ATTINY25 má pouze Timer0 a Timer1, Timer1 je 16bit, můžeme použít
    power_timer1_enable();
    TCCR1 =
        (1 << CTC1) | (1 << CS13) | (1 << CS11); // CTC, prescaler 1024
    // F_CPU/1024 = 976 Hz, pro 20 Hz potřebujeme přerušení každých 49 (zaokrouhleně 49) ticků
    OCR1C = 48; // 0...48 = 49 ticků = 20 Hz
    TIMSK |= (1 << OCIE1A); // povolit Compare Match A interrupt
}

void timer0_off(void) {
    TCCR1 = 0;
    TIMSK &= ~(1 << OCIE1A);
    power_timer1_disable();
}

void pot_power_on(void) {
    // PB0 jako výstup a na 1 (napájení potenciometru)
    POT_POWER_DDR |= (1 << POT_POWER_PIN);
    POT_POWER_PORT |= (1 << POT_POWER_PIN);
    _delay_us(100); // počkat na ustálení napětí
}

void pot_power_off(void) {
    // PB0 jako vstup (kvůli referenci AREF), odpojit napájení
    POT_POWER_PORT &= ~(1 << POT_POWER_PIN);
    POT_POWER_DDR &= ~(1 << POT_POWER_PIN);
}

// --- Přerušení od tlačítka ---
ISR(INT0_vect) {
    set_sleep(true);

    if (!motor_on) {
        // Zapnout motor
        motor_on = true;
        peripherals_on();
        pwm_init();
        adc_init();
        timer0_init();

        // První měření potenciometru
        pot_power_on();
        adc_start();
    } else {
        // Vypnout motor
        motor_on = false;

        // Zastavit PWM, vypnout motor
        pwm_off();

        // Vypnout časovač, ADC, napájení potenciometru
        timer0_off();
        power_adc_disable();
        pot_power_off();

        peripherals_off();
    }

    set_sleep(false);
}

// --- Přerušení Timer1 Compare Match (každých ~20ms) ---
// Spustí měření potenciometru
ISR(TIMER1_COMPA_vect) {
    set_sleep(true);
    pot_power_on();
    adc_start();
    set_sleep(false);
}

// --- Přerušení po ukončení měření ADC ---
// Nastaví PWM podle hodnoty potenciometru, vypne napájení potenciometru
ISR(ADC_vect) {
    set_sleep(true);

    uint16_t adc_val = ADC;
    // Mapování 10b ADC na 8b PWM
    pwm_value = (adc_val * PWM_TOP) / ADC_MAX;
    pwm_set(pwm_value);

    pot_power_off();

    set_sleep(false);
}

// --- Hlavní program ---
int main(void) {
    cli();
    io_init();
    peripherals_off();

    // INT0 – aktivní na sestupnou hranu (tlačítko do GND), povolit přerušení
    MCUCR |= (1 << ISC01); // sestupná hrana
    GIMSK |= (1 << INT0);

    sei();

    set_sleep(false);

    // Sleep: POWER-DOWN, nejnižší spotřeba
    set_sleep_mode(SLEEP_MODE_PWR_DOWN);

    while (1) {
        // Uspíme, dokud nenastane přerušení (motor on/off, měření, ...)
        set_sleep(false);
        sleep_mode();
        // Těsně po probuzení
        set_sleep(true);
    }
}