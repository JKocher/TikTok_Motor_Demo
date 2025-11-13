/*
 * File:   main.c
 * Author: Jason Kocher
 *
 * Motor Speed Demo (PIC12F675, 4 MHz INTOSC)
 * - GP2: 1 kHz PWM to TIP122 (Pololu gearmotor)  <-- ISR ONLY
 * - GP5: Heartbeat LED (~2 Hz toggle => 250 ms)  <-- main polling loop
 * - AN0: Pot controls duty (~10%..~100%)        <-- main polling loop
 *
 * Timing:
 *   - TMR0 -> 1 ms frame start (set GP2=1), posts a 1 ms tick to main
 *   - TMR1 -> one-shot ends ON time after 'duty_us' microseconds (sets GP2=0)
 * Main builds 25 ms and 250 ms time bases from the 1 ms tick.
 * No floating point. CMCON set for digital on GP2.
 */

// ===================== CONFIG =====================
#pragma config FOSC = INTRCIO   // Internal RC oscillator, GPIO on GP4/GP5
#pragma config WDTE = OFF       // Watchdog Timer Enable (OFF)
#pragma config PWRTE = OFF      // Power-up Timer Enable (OFF)
#pragma config MCLRE = OFF      // GP3/MCLR pin function select (MCLR disabled)
#pragma config BOREN = OFF      // Brown-out Reset Enable (OFF)
#pragma config CP = OFF         // Code Protection (OFF)
#pragma config CPD = OFF        // Data Code Protection (OFF)

// ===================== INCLUDES ===================
#include <xc.h>
#include <stdint.h>

#define _XTAL_FREQ 4000000UL   // 4 MHz oscillator

// ===================== CONSTANTS ==================
// 1 kHz frame using TMR0:
// Fosc = 4 MHz -> Fcy = Fosc/4 = 1 MHz (1 us per instruction tick)
// TMR0 prescaler = 1:4 -> TMR0 tick = 4 us
// Need 1000 us period -> 1000 / 4 = 250 counts
// 256 - preload = 250  => preload = 6
#define TMR0_PRELOAD       6u      // 1 ms frame
#define PWM_PERIOD_US   1000u      // 1 kHz
#define DUTY_MIN_US      100u      // ~10%
#define DUTY_MAX_US      999u      // just under 100% to avoid boundary race

// Output bit masks
#define GP2_MASK         (1u << 2)  // Motor PWM
#define GP5_MASK         (1u << 5)  // Heartbeat LED

// Polling loop time bases
#define TICK_25MS          25u
#define TICK_250MS        250u     // LED toggle every 250 ms (2 Hz)
                                   // Change to 500 for 1 Hz if you prefer.

// ===================== SHARED STATE ====================
// ISR <-> main: system tick and duty handshake
volatile uint8_t  sys_tick_1ms = 0;        // increments every 1 ms in ISR (wraps at 255)
volatile uint16_t duty_us      = 500u;     // used by ISR only
volatile uint16_t duty_next    = 500u;     // written by main
volatile uint8_t  duty_update_pending = 0; // main->ISR flag (8-bit, atomic)

// ===================== ADC ========================
static inline uint16_t readADC(void)
{
    // Select AN0, acquisition delay, convert, 10-bit right-justified result
    ADCON0bits.CHS = 0;              // AN0
    __delay_us(10);                  // acquisition time
    ADCON0bits.GO_nDONE = 1;         // start conversion
    while (ADCON0bits.GO_nDONE);     // wait for completion
    return ((uint16_t)ADRESH << 8) | ADRESL;  // 10-bit result (ADFM=1)
}

// ===================== TIMERS INIT =================
static void init_timers(void)
{
    // ---- Timer0: 1 ms frame ----
    OPTION_REGbits.T0CS = 0;   // clock source = Fosc/4
    OPTION_REGbits.PSA  = 0;   // prescaler assigned to TMR0
    OPTION_REGbits.PS2  = 0;   // prescaler = 1:4
    OPTION_REGbits.PS1  = 0;
    OPTION_REGbits.PS0  = 1;
    TMR0 = TMR0_PRELOAD;
    INTCONbits.T0IF = 0;
    INTCONbits.T0IE = 1;       // enable TMR0 interrupt

    // ---- Timer1: one-shot for PWM ON duration ----
    // TMR1 clock = Fosc/4 (1 us per increment), prescaler = 1:1
    T1CONbits.TMR1CS  = 0;     // clock from Fosc/4
    T1CONbits.T1CKPS1 = 0;     // prescaler 1:1
    T1CONbits.T1CKPS0 = 0;
    T1CONbits.TMR1ON  = 0;     // off until each frame starts
    PIR1bits.TMR1IF   = 0;     // clear pending
    PIE1bits.TMR1IE   = 1;     // enable TMR1 interrupt

    INTCONbits.PEIE = 1;       // peripheral interrupts enable (for TMR1)
    INTCONbits.GIE  = 1;       // global interrupts enable
}

// ===================== INTERRUPT (PWM ONLY) ============
void __interrupt() isr(void)
{
    // ---- 1 ms frame start ----
    if (INTCONbits.T0IF)
    {
        INTCONbits.T0IF = 0;
        TMR0 = TMR0_PRELOAD;

        // Post 1 ms tick to main (8-bit, wraps naturally)
        sys_tick_1ms++;

        // Accept new duty from main (double-buffered, atomic in ISR)
        if (duty_update_pending) {
            uint16_t d = duty_next;
            if (d < DUTY_MIN_US) d = DUTY_MIN_US;
            if (d > DUTY_MAX_US) d = DUTY_MAX_US;
            duty_us = d;
            duty_update_pending = 0;
        }

        // Start PWM ON: GP2 = 1 (bit op only; do not write full port)
        GPIObits.GP2 = 1;

        // Arm Timer1 one-shot to end ON time after 'duty_us' us
        PIE1bits.TMR1IE = 0;        // mask TMR1 during reload
        T1CONbits.TMR1ON = 0;
        PIR1bits.TMR1IF = 0;

        // Preload so overflow delay (us) = duty_us (1 us per tick)
        // Overflow when TMR1 rolls from 0xFFFF to 0x0000:
        // preload = 65536 - duty_us
        uint16_t preload = (uint16_t)(0x10000u - duty_us);
        TMR1H = (uint8_t)(preload >> 8);
        TMR1L = (uint8_t)(preload & 0xFF);

        PIR1bits.TMR1IF = 0;
        T1CONbits.TMR1ON = 1;       // start one-shot
        PIE1bits.TMR1IE = 1;        // unmask TMR1
    }

    // ---- End of PWM ON time ----
    if (PIR1bits.TMR1IF && PIE1bits.TMR1IE)
    {
        PIR1bits.TMR1IF = 0;        // clear flag
        T1CONbits.TMR1ON = 0;       // stop until next frame
        GPIObits.GP2 = 0;           // PWM OFF (bit op only)
    }
}

// ===================== MAIN (Polling) ==================
void main(void)
{
    // ---- Digital / Analog setup ----
    TRISIO = 0b00001001;   // GP0 (AN0) input, GP3 input; GP2, GP5 outputs
    ANSEL  = 0b00000001;   // AN0 enabled (others digital)
    // ADCON0: ADFM=1 (right-justified), Vref=Vdd, AN0 selected, ADC ON
    ADCON0 = 0b10000001;   // ADFM=1 | VCFG=0 | CHS=000 | GO=0 | ADON=1
    CMCON  = 0b00000111;   // Comparators OFF (GP2 digital), lowest power
    VRCON  = 0b00000000;   // Vref OFF

    // ---- Initialize outputs ----
    GPIObits.GP2 = 0;      // motor off
    GPIObits.GP5 = 0;      // LED off

    // ---- Start timers ----
    init_timers();

    // ---- Polling loop state ----
    uint8_t last_tick = sys_tick_1ms;   // snapshot of 1 ms tick
    uint8_t acc_25ms = 0;               // 0..24
    uint8_t acc_250ms = 0;              // 0..249
    uint8_t led_state = 0;              // cached LED state (0/1)

    while (1)
    {
        // Drain 1 ms ticks so we never miss time even if work takes >1 ms
        uint8_t now = sys_tick_1ms;
        uint8_t delta = (uint8_t)(now - last_tick);

        while (delta--)
        {
            last_tick++;

            // ----------- 25 ms time base -----------
            if (++acc_25ms >= TICK_25MS) {
                acc_25ms = 0;

                // Read ADC and post new duty (double-buffered; no GIE fiddling)
                uint16_t adc = readADC();  // ~100 µs typical
                // Map 0..1023 -> 100..999 us
                uint16_t new_duty = (uint16_t)(DUTY_MIN_US +
                    ((uint32_t)adc * (DUTY_MAX_US - DUTY_MIN_US)) / 1023u);

                duty_next = new_duty;       // 16-bit store is fine; ISR doesn't read duty_next partially
                duty_update_pending = 1;    // post update for ISR to consume at next frame
            }

            // ----------- 250 ms time base -----------
            if (++acc_250ms >= TICK_250MS) {
                acc_250ms = 0;

                // Toggle LED (bit ops only; no full-port writes)
                led_state ^= 1u;
                if (led_state) { GPIObits.GP5 = 1; } else { GPIObits.GP5 = 0; }
            }
        }

        // Optional: do other non-timed tasks here
        // (Keep it short; PWM timing lives in ISR)
    }
}
