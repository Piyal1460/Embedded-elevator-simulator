/*
 * main_mega.c - Elevator Control System (Arduino MEGA / ATmega2560)
 *
 * Created: 2025
 * Authors: Anafi Nur'aini, Aleksei Romanenko
 *
 * Description:
 *   Master controller for the elevator system.
 *   Handles keypad input, LCD display, and state machine logic.
 *   Communicates with Arduino UNO (slave) via SPI.
 *
 * Pin assignments:
 *   LCD  : E=D11(PB5), RW=D10(PB4), RS=D9(PH6),
 *          D4=D3(PE5), D5=D4(PG5), D6=D5(PE3), D7=D6(PH3)
 *   Keypad: PORT K (pins A8-A15)
 *   Obstacle button: D19 (pin 19, active LOW with external pull-up)
 */

#include "mcu.h"
#include "uart.h"
#include "keypad.h"
#include "lcd.h"
#include <util/delay.h>
#include <string.h>
#include <stdio.h>
#include <inttypes.h>
#include <avr/io.h>

/* =========================================================
   SPI Commands sent to UNO
   ========================================================= */

#define CMD_LED_MOVE_ON     0x01    /* Turn on movement LED */
#define CMD_LED_MOVE_OFF    0x02    /* Turn off movement LED */
#define CMD_LED_DOOR_ON     0x03    /* Turn on door LED */
#define CMD_LED_DOOR_OFF    0x04    /* Turn off door LED */
#define CMD_OBSTACLE        0x05    /* Blink obstacle LED 3x + play melody */
#define CMD_BUZZER_STOP     0x06    /* Stop buzzer */

/**
 * Initialize SPI in master mode on ATmega2560.
 * SCK=PB1(pin52), MOSI=PB2(pin51), MISO=PB3(pin50), SS=PB0(pin53)
 */
static void spi_master_init(void)
{
    /* Set MOSI, SCK, SS as output; MISO as input */
    DDRB |=  (1 << PB1) | (1 << PB2) | (1 << PB0);
    DDRB &= ~(1 << PB3);

    /* SS high (deselect slave) */
    PORTB |= (1 << PB0);

    /* Enable SPI, master mode, clock = F_CPU/16 */
    SPCR = (1 << SPE) | (1 << MSTR) | (1 << SPR0);
}

/**
 * Send one byte to UNO via SPI.
 * Pulls SS low, transmits, waits for completion, pulls SS high.
 */
static void spi_send(uint8_t data)
{
    PORTB &= ~(1 << PB0);   /* SS low: select slave */
    SPDR = data;             /* Start transmission */
    while (!(SPSR & (1 << SPIF))); /* Wait until transmission complete */
    PORTB |= (1 << PB0);    /* SS high: deselect slave */
    _delay_us(10);           /* Small gap between transmissions */
}

/* =========================================================
   Constants & Macros
   ========================================================= */

#define NO_KEY_PRESSED      (0xFF)  /* Value returned by KEYPAD_GetKey() when no key is pressed */
#define LCD_MAX_STRING      (32)    /* Maximum string length for LCD output */

#define FLOOR_MIN           (0)     /* Minimum floor number */
#define FLOOR_MAX           (99)    /* Maximum floor number */

#define DELAY_PER_FLOOR_MS  (1000)  /* Time in ms to travel one floor */
#define DELAY_DOOR_OPEN_MS  (3000)  /* Door stays open for 3 seconds */
#define DELAY_DOOR_CLOSE_MS (2000)  /* Door closing animation lasts 2 seconds */
#define DELAY_FAULT_MS      (2000)  /* Time to display fault message */
#define DELAY_BLINK_MS      (300)   /* Obstacle LED blink period (for future SPI use) */

/* Obstacle button on pin 19 = PD2 on ATmega2560 */
#define OBSTACLE_DDR        DDRD
#define OBSTACLE_PIN        PIND
#define OBSTACLE_BIT        2       /* PD2 = digital pin 19 on MEGA */

/* =========================================================
   State Machine Definition
   ========================================================= */

typedef enum {
    STATE_IDLE,              /* Waiting for floor input */
    STATE_GOING_UP,          /* Elevator moving upward */
    STATE_GOING_DOWN,        /* Elevator moving downward */
    STATE_DOOR_OPENING,      /* Door is opening (3s) */
    STATE_DOOR_CLOSING,      /* Door is closing (2s) */
    STATE_OBSTACLE,          /* Obstacle detected while door open */
    STATE_FAULT              /* Invalid floor selected (same floor) */
} ElevatorState;

/* =========================================================
   Global Variables
   ========================================================= */

static ElevatorState current_state = STATE_IDLE; /* Current state of the elevator */
static int8_t current_floor        = 0;          /* Current floor (0-99) */
static int8_t target_floor         = -1;         /* Target floor selected by user (-1 = none) */
static char   lcd_buf[32];                        /* Buffer for LCD string formatting */
static char   input_buf[3];                       /* Buffer for floor input (up to 2 digits + null) */
static uint8_t input_len           = 0;           /* Number of digits entered so far */

/* =========================================================
   Error Handler
   ========================================================= */

/**
 * Non-zero return code indicates a critical fault.
 * Halts execution in an infinite loop.
 */
static void handle_error(uint8_t return_code)
{
    if (return_code)
    {
        while (1);
    }
}

/* =========================================================
   LCD Helper
   ========================================================= */

/**
 * Protected write to LCD.
 * Checks that the string is valid (null-terminated, not too long).
 * Also echoes output to UART for debugging.
 */
static void write_to_lcd(const char *string)
{
    uint8_t len = strnlen(string, LCD_MAX_STRING);
    if (LCD_MAX_STRING == len)
    {
        printf("LCD error: string too long or missing null-terminator.\r\n");
        handle_error(1);
    }
    else
    {
        printf("LCD: '%s'\r\n", string);
        lcd_puts(string);
    }
}

/* =========================================================
   Obstacle Button Helper
   ========================================================= */

/**
 * Returns 1 if the obstacle button is currently pressed (pin LOW).
 * Button wiring: 5V -- resistor -- pin19 -- button -- GND
 * So pressed = LOW.
 */
static uint8_t obstacle_is_pressed(void)
{
    return !(OBSTACLE_PIN & (1 << OBSTACLE_BIT));
}

/* =========================================================
   Setup
   ========================================================= */

/**
 * Initializes UART, LCD, Keypad, and obstacle button pin.
 */
static void setup(void)
{
    /* Initialize UART for debug output */
    uint8_t rc = setup_uart_io();
    handle_error(rc);

    /* Initialize LCD */
    printf("Initializing LCD...\r\n");
    lcd_init(LCD_DISP_ON);
    lcd_clrscr();
    printf("LCD ready.\r\n");

    /* Initialize Keypad */
    KEYPAD_Init();
    printf("Keypad ready.\r\n");

    /* Configure obstacle button pin as input (no internal pull-up, external pull-up used) */
    OBSTACLE_DDR &= ~(1 << OBSTACLE_BIT);
    printf("Obstacle button ready on PD2 (pin 19).\r\n");

    /* Initialize SPI as master */
    spi_master_init();
    printf("SPI master ready.\r\n");

    /* Show welcome message */
    lcd_clrscr();
    write_to_lcd("Elevator Ready");
    _delay_ms(1000);
}

/* =========================================================
   State Handlers
   ========================================================= */

/**
 * STATE_IDLE
 * Displays prompt, reads keypad digits, waits for '#' to confirm floor.
 * Transitions to GOING_UP, GOING_DOWN, or FAULT.
 */
static void handle_idle(void)
{
    /* Display prompt on line 1 */
    lcd_clrscr();
    lcd_gotoxy(0, 0);
    write_to_lcd("Choose floor:");

    /* Show current input on line 2 */
    lcd_gotoxy(0, 1);
    if (input_len == 0)
        write_to_lcd("Floor: _");
    else
    {
        snprintf(lcd_buf, sizeof(lcd_buf), "Floor: %s", input_buf);
        write_to_lcd(lcd_buf);
    }

    /* Read keypad */
    uint8_t key = KEYPAD_GetKey();

    if (key == NO_KEY_PRESSED)
        return;

    printf("Key: %c\r\n", key);

    /* Numeric digit entered */
    if (key >= '0' && key <= '9')
    {
        /* Maximum 2 digits for floors 0-99 */
        if (input_len < 2)
        {
            input_buf[input_len] = key;
            input_len++;
            input_buf[input_len] = '\0'; /* Keep null-terminated */
        }
    }
    /* '*' clears current input */
    else if (key == '*')
    {
        input_len = 0;
        input_buf[0] = '\0';
    }
    /* '#' confirms the floor selection */
    else if (key == '#')
    {
        if (input_len == 0)
        {
            /* No input yet, ignore */
            return;
        }

        /* Parse entered floor number */
        target_floor = (int8_t)atoi(input_buf);

        /* Reset input buffer */
        input_len = 0;
        input_buf[0] = '\0';

        printf("Target floor: %d, Current floor: %d\r\n", target_floor, current_floor);

        /* Check for FAULT: same floor selected */
        if (target_floor == current_floor)
        {
            current_state = STATE_FAULT;
        }
        /* Go up */
        else if (target_floor > current_floor)
        {
            current_state = STATE_GOING_UP;
        }
        /* Go down */
        else
        {
            current_state = STATE_GOING_DOWN;
        }
    }
}

/**
 * STATE_GOING_UP
 * Increments current floor toward target, 1 floor per second.
 * Updates LCD each step. Transitions to DOOR_OPENING on arrival.
 */
static void handle_going_up(void)
{
    printf("Going up: floor %d -> %d\r\n", current_floor, target_floor);

    while (current_floor < target_floor)
    {
        current_floor++;

        /* Update LCD */
        lcd_clrscr();
        lcd_gotoxy(0, 0);
        write_to_lcd("Going UP");
        lcd_gotoxy(0, 1);
        snprintf(lcd_buf, sizeof(lcd_buf), "[%d]", current_floor);
        write_to_lcd(lcd_buf);

        spi_send(CMD_LED_MOVE_ON);  /* Tell UNO to turn on movement LED */

        _delay_ms(DELAY_PER_FLOOR_MS);
    }

    spi_send(CMD_LED_MOVE_OFF);  /* Tell UNO to turn off movement LED */

    current_state = STATE_DOOR_OPENING;
}

/**
 * STATE_GOING_DOWN
 * Decrements current floor toward target, 1 floor per second.
 * Updates LCD each step. Transitions to DOOR_OPENING on arrival.
 */
static void handle_going_down(void)
{
    printf("Going down: floor %d -> %d\r\n", current_floor, target_floor);

    while (current_floor > target_floor)
    {
        current_floor--;

        /* Update LCD */
        lcd_clrscr();
        lcd_gotoxy(0, 0);
        write_to_lcd("Going DOWN");
        lcd_gotoxy(0, 1);
        snprintf(lcd_buf, sizeof(lcd_buf), "[%d]", current_floor);
        write_to_lcd(lcd_buf);

        spi_send(CMD_LED_MOVE_ON);  /* Tell UNO to turn on movement LED */

        _delay_ms(DELAY_PER_FLOOR_MS);
    }

    spi_send(CMD_LED_MOVE_OFF);  /* Tell UNO to turn off movement LED */

    current_state = STATE_DOOR_OPENING;
}

/**
 * STATE_DOOR_OPENING
 * Displays "Door open" for 3 seconds.
 * Checks obstacle button during this time.
 * Transitions to OBSTACLE or DOOR_CLOSING.
 */
static void handle_door_opening(void)
{
    printf("Door opening...\r\n");

    lcd_clrscr();
    lcd_gotoxy(0, 0);
    write_to_lcd("Door open");
    lcd_gotoxy(0, 1);
    snprintf(lcd_buf, sizeof(lcd_buf), "Floor: %d", current_floor);
    write_to_lcd(lcd_buf);

    spi_send(CMD_LED_DOOR_ON);  /* Tell UNO to turn on door LED */

    /* Wait 3 seconds, checking obstacle button every 100ms */
    for (uint16_t i = 0; i < (DELAY_DOOR_OPEN_MS / 100); i++)
    {
        if (obstacle_is_pressed())
        {
            printf("Obstacle detected during door open!\r\n");
            spi_send(CMD_LED_DOOR_OFF);  /* Turn off door LED */
            current_state = STATE_OBSTACLE;
            return;
        }
        _delay_ms(100);
    }

    spi_send(CMD_LED_DOOR_OFF);  /* Tell UNO to turn off door LED */

    current_state = STATE_DOOR_CLOSING;
}

/**
 * STATE_OBSTACLE
 * Displays "Obstacle detected".
 * Waits for any keypad key press to stop the buzzer melody.
 * Transitions back to DOOR_CLOSING.
 */
static void handle_obstacle(void)
{
    printf("Obstacle state!\r\n");

    lcd_clrscr();
    lcd_gotoxy(0, 0);
    write_to_lcd("Obstacle");
    lcd_gotoxy(0, 1);
    write_to_lcd("detected!");

    spi_send(CMD_OBSTACLE);  /* Tell UNO to blink obstacle LED 3x and play Fur Elise */

    /* Wait for any keypad key press to stop the buzzer */
    printf("Waiting for keypad press to stop buzzer...\r\n");
    uint8_t key = NO_KEY_PRESSED;
    while (key == NO_KEY_PRESSED)
    {
        key = KEYPAD_GetKey();
        _delay_ms(50);
    }
    printf("Key pressed: %c, stopping buzzer.\r\n", key);

    spi_send(CMD_BUZZER_STOP);  /* Tell UNO to stop the buzzer */

    current_state = STATE_DOOR_CLOSING;
}

/**
 * STATE_DOOR_CLOSING
 * Displays "Door closing" for 2 seconds.
 * Transitions back to IDLE.
 */
static void handle_door_closing(void)
{
    printf("Door closing...\r\n");

    lcd_clrscr();
    lcd_gotoxy(0, 0);
    write_to_lcd("Door closing");
    lcd_gotoxy(0, 1);
    snprintf(lcd_buf, sizeof(lcd_buf), "Floor: %d", current_floor);
    write_to_lcd(lcd_buf);

    spi_send(CMD_LED_DOOR_ON);  /* Tell UNO to turn on door LED */

    /* Wait 2 seconds, checking obstacle button every 100ms */
    for (uint16_t i = 0; i < (DELAY_DOOR_CLOSE_MS / 100); i++)
    {
        if (obstacle_is_pressed())
        {
            printf("Obstacle detected during door closing!\r\n");
            spi_send(CMD_LED_DOOR_OFF);  /* Turn off door LED */
            current_state = STATE_OBSTACLE;
            return;
        }
        _delay_ms(100);
    }

    spi_send(CMD_LED_DOOR_OFF);  /* Tell UNO to turn off door LED */

    current_state = STATE_IDLE;
}

/**
 * STATE_FAULT
 * Displays "Same floor" for 2 seconds.
 * Transitions back to IDLE.
 */
static void handle_fault(void)
{
    printf("Fault: same floor selected (%d).\r\n", current_floor);

    lcd_clrscr();
    lcd_gotoxy(0, 0);
    write_to_lcd("Same floor!");
    lcd_gotoxy(0, 1);
    snprintf(lcd_buf, sizeof(lcd_buf), "Floor: %d", current_floor);
    write_to_lcd(lcd_buf);

    _delay_ms(DELAY_FAULT_MS);

    current_state = STATE_IDLE;
}

/* =========================================================
   Main
   ========================================================= */

int main(void)
{
    setup();

    /* Start in IDLE state */
    current_state = STATE_IDLE;

    while (1)
    {
        switch (current_state)
        {
            case STATE_IDLE:
                handle_idle();
                break;

            case STATE_GOING_UP:
                handle_going_up();
                break;

            case STATE_GOING_DOWN:
                handle_going_down();
                break;

            case STATE_DOOR_OPENING:
                handle_door_opening();
                break;

            case STATE_OBSTACLE:
                handle_obstacle();
                break;

            case STATE_DOOR_CLOSING:
                handle_door_closing();
                break;

            case STATE_FAULT:
                handle_fault();
                break;

            default:
                /* Should never happen — reset to IDLE as safety measure */
                printf("Unknown state! Resetting to IDLE.\r\n");
                current_state = STATE_IDLE;
                break;
        }
    }

    return 0;
}