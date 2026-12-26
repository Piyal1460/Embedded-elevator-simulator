/*
 * main_uno.c - Elevator Control System (Arduino UNO / ATmega328p)
 *
 * Created: 2025
 * Authors: Anafi Nur'aini, Aleksei Romanenko
 *
 * Description:
 *   Slave controller for the elevator system.
 *   Receives commands from Arduino MEGA via SPI.
 *   Controls LEDs and buzzer accordingly.
 *
 * Pin assignments:
 *   LED mouvement : Digital 2 (PD2)
 *   LED porte     : Digital 3 (PD3)
 *   LED obstacle  : Digital 5 (PD5)
 *   Buzzer        : Digital 6 (PD6)
 *   SPI MOSI      : Digital 11 (PB3) - input from MEGA
 *   SPI MISO      : Digital 12 (PB4) - output to MEGA
 *   SPI SCK       : Digital 13 (PB5) - clock from MEGA
 *   SPI SS        : Digital 10 (PB2) - slave select from MEGA
 *
 * SPI Commands received from MEGA:
 *   0x01 -> LED mouvement ON
 *   0x02 -> LED mouvement OFF
 *   0x03 -> LED porte ON
 *   0x04 -> LED porte OFF
 *   0x05 -> LED obstacle clignote 3x + buzzer joue Fur Elise
 *   0x06 -> Stop buzzer
 */

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdint.h>

/* =========================================================
   Constants & Macros
   ========================================================= */

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

/* SPI Commands from MEGA */
#define CMD_LED_MOVE_ON     0x01    /* Turn on movement LED */
#define CMD_LED_MOVE_OFF    0x02    /* Turn off movement LED */
#define CMD_LED_DOOR_ON     0x03    /* Turn on door LED */
#define CMD_LED_DOOR_OFF    0x04    /* Turn off door LED */
#define CMD_OBSTACLE        0x05    /* Blink obstacle LED 3x + play melody */
#define CMD_BUZZER_STOP     0x06    /* Stop buzzer */

/* LED and Buzzer pin definitions (PORT D) */
#define LED_MOVE_PIN        2       /* PD2 - Digital 2 */
#define LED_DOOR_PIN        3       /* PD3 - Digital 3 */
#define LED_OBSTACLE_PIN    5       /* PD5 - Digital 5 */
#define BUZZER_PIN          6       /* PD6 - Digital 6 */

/* Blink timing */
#define BLINK_ON_MS         300
#define BLINK_OFF_MS        300

/* =========================================================
   Fur Elise Notes (frequencies in Hz)
   ========================================================= */

/* Note frequencies */
#define NOTE_E5   659
#define NOTE_DS5  622
#define NOTE_E5_  659
#define NOTE_B4   494
#define NOTE_D5   587
#define NOTE_C5   523
#define NOTE_A4   440
#define NOTE_C4   262
#define NOTE_E4   330
#define NOTE_A4_  440
#define NOTE_B4_  494
#define NOTE_GS4  415
#define NOTE_B4__ 494
#define NOTE_E5__ 659
#define REST      0

/* Note durations in ms - slower tempo */
#define Q   700     /* quarter note */
#define E   350     /* eighth note */
#define H   1400    /* half note */

/* Melody: pairs of {frequency, duration_ms} */
static const uint16_t fur_elise[][2] = {
    {NOTE_E5,  E}, {NOTE_DS5, E}, {NOTE_E5,  E}, {NOTE_DS5, E},
    {NOTE_E5,  E}, {NOTE_B4,  E}, {NOTE_D5,  E}, {NOTE_C5,  E},
    {NOTE_A4,  Q}, {REST,     E}, {NOTE_C4,  E}, {NOTE_E4,  E},
    {NOTE_A4_, E}, {NOTE_B4_, Q}, {REST,     E}, {NOTE_E4,  E},
    {NOTE_GS4, E}, {NOTE_B4__,E}, {NOTE_C5,  Q}, {REST,     E},
    {NOTE_E4,  E}, {NOTE_E5__,E}, {NOTE_DS5, E}, {NOTE_E5,  E},
    {NOTE_DS5, E}, {NOTE_E5,  E}, {NOTE_B4,  E}, {NOTE_D5,  E},
    {NOTE_C5,  E}, {NOTE_A4,  H}
};

#define FUR_ELISE_LEN (sizeof(fur_elise) / sizeof(fur_elise[0]))

/* =========================================================
   Global Variables
   ========================================================= */

volatile uint8_t spi_command    = 0x00;    /* Last SPI command received */
volatile uint8_t spi_received   = 0;       /* Flag: new command available */
volatile uint8_t buzzer_playing = 0;       /* Flag: buzzer currently active */
volatile uint8_t buzzer_stop    = 0;       /* Flag: stop buzzer requested */

/* =========================================================
   SPI Interrupt (Slave)
   Triggered when MEGA sends a byte via SPI
   ========================================================= */

ISR(SPI_STC_vect)
{
    uint8_t cmd = SPDR;     /* Read received byte from SPI data register */

    if (cmd == CMD_BUZZER_STOP)
    {
        buzzer_stop = 1;    /* Signal main loop to stop buzzer */
    }
    else
    {
        spi_command  = cmd;
        spi_received = 1;   /* Signal main loop to process command */
    }
}

/* =========================================================
   Buzzer Helper (tone generation using busy-wait)
   ========================================================= */

/**
 * Play a tone on the buzzer at the given frequency for duration_ms milliseconds.
 * Uses busy-wait toggling of the buzzer pin.
 * Returns early if buzzer_stop flag is set.
 */
static void play_tone(uint16_t freq, uint16_t duration_ms)
{
    if (freq == REST)
    {
        /* Silence: just wait */
        for (uint16_t i = 0; i < duration_ms; i++)
        {
            if (buzzer_stop) return;
            _delay_ms(1);
        }
        return;
    }

    /* Calculate half-period in microseconds */
    uint16_t half_period_us = (uint16_t)(1000000UL / (2UL * freq));

    /* Number of toggles needed for the full duration */
    uint32_t toggles = ((uint32_t)duration_ms * 1000UL) / half_period_us;

    for (uint32_t i = 0; i < toggles; i++)
    {
        if (buzzer_stop) return;

        /* Toggle buzzer pin */
        PORTD ^= (1 << BUZZER_PIN);

        /* Wait half period - approximate with _delay_us loops */
        uint16_t us = half_period_us;
        while (us--)
        {
            _delay_us(1);
        }
    }

    /* Make sure buzzer pin is LOW after tone */
    PORTD &= ~(1 << BUZZER_PIN);
}

/**
 * Play Fur Elise in a loop until buzzer_stop is set.
 * Obstacle LED stays ON during the entire melody.
 * LED is turned OFF by CMD_BUZZER_STOP handler in main loop.
 */
static void play_fur_elise(void)
{
    buzzer_playing = 1;
    buzzer_stop    = 0;

    /* Loop melody until MEGA sends CMD_BUZZER_STOP */
    while (!buzzer_stop)
    {
        for (uint8_t i = 0; i < FUR_ELISE_LEN; i++)
        {
            if (buzzer_stop) break;
            play_tone(fur_elise[i][0], fur_elise[i][1]);
            _delay_ms(50);  /* Gap between notes */
        }
    }

    /* Make sure buzzer is off after melody */
    PORTD &= ~(1 << BUZZER_PIN);
    buzzer_playing = 0;
    buzzer_stop    = 0;
}

/* =========================================================
   LED Helpers
   ========================================================= */

/** Blink obstacle LED 3 times */
static void blink_obstacle_led(void)
{
    for (uint8_t i = 0; i < 3; i++)
    {
        PORTD |=  (1 << LED_OBSTACLE_PIN);  /* ON */
        _delay_ms(BLINK_ON_MS);
        PORTD &= ~(1 << LED_OBSTACLE_PIN);  /* OFF */
        _delay_ms(BLINK_OFF_MS);
    }
}

/* =========================================================
   SPI Setup
   ========================================================= */

/**
 * Initialize SPI in slave mode.
 * MISO (PB4) is output, all others are inputs.
 * Enable SPI interrupt.
 */
static void spi_slave_init(void)
{
    /* MISO as output, rest as input */
    DDRB |= (1 << PB4);
    DDRB &= ~((1 << PB2) | (1 << PB3) | (1 << PB5));

    /* Enable SPI + SPI interrupt, slave mode */
    SPCR = (1 << SPE) | (1 << SPIE);
}

/* =========================================================
   Setup
   ========================================================= */

/**
 * Initialize pins, SPI, and enable global interrupts.
 */
static void setup(void)
{
    /* Configure LED and buzzer pins as output */
    DDRD |= (1 << LED_MOVE_PIN)     |
            (1 << LED_DOOR_PIN)     |
            (1 << LED_OBSTACLE_PIN) |
            (1 << BUZZER_PIN);

    /* All LEDs and buzzer OFF initially */
    PORTD &= ~((1 << LED_MOVE_PIN)     |
               (1 << LED_DOOR_PIN)     |
               (1 << LED_OBSTACLE_PIN) |
               (1 << BUZZER_PIN));

    /* Initialize SPI as slave */
    spi_slave_init();

    /* Enable global interrupts */
    sei();
}

/* =========================================================
   Command Handler
   ========================================================= */

/**
 * Process a received SPI command.
 */
static void handle_command(uint8_t cmd)
{
    switch (cmd)
    {
        case CMD_LED_MOVE_ON:
            /* Turn on movement LED */
            PORTD |= (1 << LED_MOVE_PIN);
            break;

        case CMD_LED_MOVE_OFF:
            /* Turn off movement LED */
            PORTD &= ~(1 << LED_MOVE_PIN);
            break;

        case CMD_LED_DOOR_ON:
            /* Turn on door LED */
            PORTD |= (1 << LED_DOOR_PIN);
            break;

        case CMD_LED_DOOR_OFF:
            /* Turn off door LED */
            PORTD &= ~(1 << LED_DOOR_PIN);
            break;

        case CMD_OBSTACLE:
            /* Blink obstacle LED 3 times, then keep it ON and play Fur Elise in loop */
            blink_obstacle_led();
            PORTD |= (1 << LED_OBSTACLE_PIN);  /* LED stays ON during melody */
            play_fur_elise();
            /* LED turned off when CMD_BUZZER_STOP received */
            PORTD &= ~(1 << LED_OBSTACLE_PIN);
            break;

        case CMD_BUZZER_STOP:
            /* buzzer_stop flag already set in ISR, LED will be turned off in CMD_OBSTACLE handler */
            buzzer_stop = 1;
            break;

        default:
            /* Unknown command, ignore */
            break;
    }
}

/* =========================================================
   Main
   ========================================================= */

int main(void)
{
    setup();

    while (1)
    {
        /* Check if a new SPI command was received */
        if (spi_received)
        {
            spi_received = 0;           /* Clear flag */
            handle_command(spi_command);
        }
    }

    return 0;
}