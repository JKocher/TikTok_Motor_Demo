/*
 * File:   main.c
 * Author: Jason Kocher
 *
 * Motor Speed Demo with Lookup Table and Set Point Cycling (PIC12F675, 4 MHz INTOSC)
 * - 14 fixed PWM setpoints (30% to 90%) cycled through automatically
 * - GP2: 1 kHz PWM to TIP122 (Pololu gearmotor) ? ISR only
 * - GP5: Heartbeat LED (toggle every 250 ms) ? main
 * - AN0: Potentiometer sets delay between setpoint changes (250 ms to 2 sec)
 */

// ===================== CONFIG =====================
#pragma config FOSC = INTRCIO
#pragma config WDTE = OFF
#pragma config PWRTE = OFF
#pragma config MCLRE = OFF
#pragma config BOREN = OFF
#pragma config CP = OFF
#pragma config CPD = OFF

// ===================== INCLUDES ===================
#include <xc.h>
#include <stdint.h>

#define _XTAL_FREQ 4000000UL  // 4 MHz internal oscillator

// ===================== CONSTANTS ==================
#define TMR0_PRELOAD     6u    // 1 ms tick
#define PWM_PERIOD_US 1000u
#define DUTY_MIN_US     100u
#define DUTY_MAX_US     999u
#define LOOKUP_SIZE       14

#define GP2_MASK        (1u << 2)
#define GP5_MASK        (1u << 5)

#define TICK_25MS        25u
#define TICK_250MS      250u

// Delay mapping (from pot ADC):
#define DELAY_MIN_MS    250u
#define DELAY_MAX_MS   2000u

// ===================== SHARED STATE ====================
volatile uint8_t  sys_tick_1ms = 0;          // 1 ms tick
volatile uint16_t duty_us      = 500u;       // used by ISR
volatile uint16_t duty_next    = 500u;       // new value posted from main
volatile uint8_t  duty_update_pending = 0;   // flag from main

// ===================== Lookup Table ====================
// 14 values evenly spaced from 30% to 90% of 1000 us
const uint16_t duty_table[LOOKUP_SIZE] = {
    300, 343, 386, 429, 471, 514, 557,
    600, 643, 686, 729, 771, 814, 857
};

// ===================== ADC ========================
static inline uint16_t readADC(void)
{
    ADCON0bits.CHS = 0;
    __delay_us(10);
    ADCON0bits.GO_nDONE = 1;
    while (ADCON0bits.GO_nDONE);
    return ((uint16_t)ADRESH << 8) | ADRESL;
}

// ===================== TIMERS INIT =================
static void init_timers(void)
{
    OPTION_REGbits.T0CS = 0;
    OPTION_REGbits.PSA  = 0;
    OPTION_REGbits.PS2  = 0;
    OPTION_REGbits.PS1  = 0;
    OPTION_REGbits.PS0  = 1;
    TMR0 = TMR0_PRELOAD;
    INTCONbits.T0IF = 0;
    INTCONbits.T0IE = 1;

    T1CONbits.TMR1CS  = 0;
    T1CONbits.T1CKPS1 = 0;
    T1CONbits.T1CKPS0 = 0;
    T1CONbits.TMR1ON  = 0;
    PIR1bits.TMR1IF   = 0;
    PIE1bits.TMR1IE   = 1;

    INTCONbits.PEIE = 1;
    INTCONbits.GIE  = 1;
}

// ===================== INTERRUPT ===================
void __interrupt() isr(void)
{
    if (INTCONbits.T0IF)
    {
        INTCONbits.T0IF = 0;
        TMR0 = TMR0_PRELOAD;
        sys_tick_1ms++;

        if (duty_update_pending) {
            uint16_t d = duty_next;
            if (d < DUTY_MIN_US) d = DUTY_MIN_US;
            if (d > DUTY_MAX_US) d = DUTY_MAX_US;
            duty_us = d;
            duty_update_pending = 0;
        }

        GPIObits.GP2 = 1;

        PIE1bits.TMR1IE = 0;
        T1CONbits.TMR1ON = 0;
        PIR1bits.TMR1IF = 0;

        uint16_t preload = (uint16_t)(0x10000u - duty_us);
        TMR1H = (uint8_t)(preload >> 8);
        TMR1L = (uint8_t)(preload & 0xFF);

        T1CONbits.TMR1ON = 1;
        PIE1bits.TMR1IE = 1;
    }

    if (PIR1bits.TMR1IF && PIE1bits.TMR1IE)
    {
        PIR1bits.TMR1IF = 0;
        T1CONbits.TMR1ON = 0;
        GPIObits.GP2 = 0;
    }
}

// ===================== MAIN =======================
void main(void)
{
    // I/O config
    TRISIO = 0b00001001;
    ANSEL  = 0b00000001;
    ADCON0 = 0b10000001;
    CMCON  = 0b00000111;
    VRCON  = 0b00000000;

    GPIObits.GP2 = 0;
    GPIObits.GP5 = 0;

    init_timers();

    uint8_t last_tick = sys_tick_1ms;
    uint8_t acc_25ms = 0;
    uint8_t acc_250ms = 0;
    uint8_t led_state = 0;

    // === Cycling through lookup table ===
    uint8_t current_index = 0;
    uint16_t pot_delay_ms = 1000;
    uint16_t delay_counter = 0;

    while (1)
    {
        uint8_t now = sys_tick_1ms;
        uint8_t delta = (uint8_t)(now - last_tick);

        while (delta--)
        {
            last_tick++;

            // --- 25 ms base: Read pot for delay mapping ---
            if (++acc_25ms >= TICK_25MS) {
                acc_25ms = 0;

                uint16_t adc = readADC();  // 0..1023
                // Map to 250..2000 ms: delay = 250 + ((adc * 1750) / 1023)
                pot_delay_ms = 250u + ((uint32_t)adc * (2000u - 250u)) / 1023u;
            }

            // --- 250 ms base: toggle LED ---
            if (++acc_250ms >= TICK_250MS) {
                acc_250ms = 0;
                led_state ^= 1;
                GPIObits.GP5 = led_state;
            }

            // --- Cycle delay timer ---
            if (++delay_counter >= pot_delay_ms) {
                delay_counter = 0;

                // Set duty from table
                duty_next = duty_table[current_index];
                duty_update_pending = 1;

                current_index++;
                if (current_index >= LOOKUP_SIZE) current_index = 0;
            }
        }

        // Background work could go here
    }
}
