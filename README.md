# CPE 301 Final Project - An Automatic Light Switch Helper

**Team members:**
- Gyemyeong Lee
- Kevin Meneses

University of Nevada, Reno - CPE 301 Embedded Systems Design, Fall 2026

## Overview

A clap- and motion-aware helper that operates an ordinary wall toggle
switch with a servo-driven fork. Two claps in a dark room flip the
light on; two more flip it off; the light also turns itself off after a
minute without motion.

Written entirely at register level on an ATmega2560. No `pinMode()`,
`digitalRead()`, `digitalWrite()`, `delay()`, `analogRead()`, `millis()`
or Serial library calls are used.

## Hardware

| Pin | Device |
|-----|--------|
| A0  | Light sensor module (AO) |
| D2  | ON button (INT4, custom ISR) |
| D3  | Sound sensor (INT5, custom ISR) |
| D4 / D5 / D6 / D7 | LEDs: OFF / IDLE / ACTIVE / ERROR |
| D8  | PIR HC-SR501 |
| D11 | SG90 servo (Timer1 Fast PWM, OC1A) |
| D18 / D19 | OFF / RESET buttons |
| D20 / D21 | DS1307 RTC (SDA / SCL) |
| D22-D27 | 16x2 HD44780 LCD, 4-bit |

## State machine

`OFF` -> `IDLE` -> `ACTIVE`, with `ERROR` reachable from IDLE and
ACTIVE whenever a peripheral health check fails. Only the RESET button
clears ERROR.

## Files

- `light_switch_helper.ino` - full firmware
- `images/` - circuit photo, per-state photos, serial monitor captures
- `report.pdf` - project report

## Demo video

[Watch on Google Drive](https://drive.google.com/file/d/1ZdH3UJ4WQIMgeC4bNKHVfDdeLA5eSoRV/view?usp=drivesdk)
(also committed here as [`CPE301_FinalProject_Demo.mov`](CPE301_FinalProject_Demo.mov))
