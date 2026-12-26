# Embedded Elevator Simulator

An AVR-based elevator control simulator built as a group project at LUT University in April 2026. Two Arduino boards work together to simulate floor selection, movement, door operation and obstacle detection.

**Mohammad Piyal** · Electrical Engineering · LUT University

## Project overview

The Arduino Mega acts as the main controller, reading a keypad, displaying the selected floor and controlling the elevator's state. The Arduino Uno receives SPI commands and controls the movement LED, door LED, obstacle LED and buzzer.

- Select a floor from 0 to 99 using a 4×4 keypad.
- Press `#` to confirm or `*` to clear the input.
- Display simulated movement and door status on the LCD.
- Detect an obstacle using a push button and activate a visual and audible warning.
- Acknowledge the warning using the keypad.
- Report an invalid request when the current floor is selected.

## Hardware and software

| Hardware | Purpose |
| --- | --- |
| Arduino Mega (ATmega2560) | SPI master, keypad, LCD and state machine |
| Arduino Uno (ATmega328P) | SPI peripheral, LEDs and buzzer |
| 4×4 keypad and character LCD | User input and status display |
| Push button | Simulated obstacle detection |
| LEDs and buzzer | Status indicators and warning |

**Software:** Embedded C, AVR-GCC, Atmel Studio, SPI, interrupts and finite state machine programming.

## How it works

```mermaid
flowchart LR
    K[4x4 keypad] --> M[Arduino Mega<br/>State machine]
    B[Obstacle button] --> M
    M --> D[Character LCD]
    M -->|SPI commands| U[Arduino Uno]
    U --> L[Status LEDs]
    U --> Z[Buzzer]
```

The system starts in the idle state. A confirmed floor request leads to upward or downward movement, followed by door opening and closing. If an obstacle is detected, the system enters the obstacle state and sends a warning command to the Uno. Selecting the current floor enters a fault state before returning to idle.

### SPI connection

Connections below follow the supplied firmware pin assignments.

| Signal | Arduino Mega | Arduino Uno |
| --- | --- | --- |
| MOSI | D51 | D11 |
| MISO | D50 | D12 |
| SCK | D52 | D13 |
| SS | D53 | D10 |
| Ground | GND | GND |

## My contribution

My main work was on the integration of the two microcontrollers and the communication between them. I also worked on the buzzer warning feature, hardware and software integration, communication testing, debugging and checking system behavior.

The elevator state machine, user interface and circuit documentation were developed collaboratively in the group. This repository preserves the original code and its author credits.

## Circuit diagrams

Original circuit illustrations from the group project report. These are educational wiring references; the SPI table above is based on the archived firmware.

| Arduino Mega | Arduino Uno |
| --- | --- |
| ![Arduino Mega circuit with keypad and LCD](docs/mega-circuit.png) | ![Arduino Uno circuit with LEDs and buzzer](docs/uno-circuit.png) |

## Repository structure

```text
firmware/
  keypadlcdtest/   Mega firmware and Atmel Studio solution
  UnoSlave/        Uno firmware and Atmel Studio solution
docs/              Original circuit illustrations
licenses/          Third-party license text
```

## Building the project

Open the two existing Atmel Studio solutions in their respective firmware directories. Build the Mega project for the ATmega2560 and the Uno project for the ATmega328P using the AVR-GCC toolchain. Each board requires its own firmware.

The archived firmware uses SPI, even though the submitted group report referred to I2C. This README follows the code. The original source has not been changed or recompiled as part of this portfolio preparation.

This is a low-voltage educational prototype, not a certified elevator or safety controller.

## Credits and licensing

Group coursework completed at LUT University. Original firmware headers and third-party copyright notices have been retained. See [NOTICES.md](NOTICES.md) for attribution and publication restrictions.
