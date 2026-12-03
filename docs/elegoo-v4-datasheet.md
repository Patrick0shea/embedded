# Datasheet: ELEGOO Smart Robot Car Kit V4.0 (with camera)

ELEGOO does not publish a datasheet for this kit. This one is compiled from
their store listing and their own V4.0 firmware, and **every value says where
it comes from**. Where only a reseller or our own project brief gives a
number, it is marked *unverified*. The last section lists what we still
have to measure on our car.

**Source key:**

| Key | Source |
|---|---|
| **S** | ELEGOO EU store listing |
| **F** | ELEGOO's official V4.0 firmware (v2.1.2) |
| **W** | ELEGOO wiki notice about board revisions |
| **B** | our project brief (spec values, *unverified*) |
| **R** | third party: a reseller or community package (*unverified*) |
| **U** | standard Arduino UNO R3 figure |

Links are in [Sources](#sources).

## Overview

| | | Src |
|---|---|---|
| Product | Smart Robot Car Kit V4.0 (With Camera) | S |
| SKU | EL-KIT-027 | S |
| Price | €69.99 (EU store, December 2026) | S |
| Platform | Arduino, built around an ELEGOO UNO R3 board | S |
| Kit | "24 kinds of module parts"; modules plug in with XH2.54 connectors | S |
| Age | 13+, "requires basic electronic knowledge" | S |
| Control | IR remote; phone/tablet app (Android and iOS) | S |
| Built-in modes | obstacle avoidance, line tracking, object following, IR remote, app/serial control | S, F |

## Mechanical

| | | Src |
|---|---|---|
| Body | 263 × 145 mm | B |
| Mass | about 1.1 kg | B |
| Drive | 4 DC gear motors, 2 per side, skid steer: the motor driver has one channel per side | F, B |
| Motors | TT gear motors, 1:48, about 200 rpm at 6 V | B |
| Wheels | 65 mm diameter | B |
| Top speed | about 0.7 m/s (200 rpm × π × 65 mm) | B, derived |

## Power

| | | Src |
|---|---|---|
| Battery | 2-cell Li-ion pack, about 7.4 V nominal, 8.4 V full | F (thresholds), R |
| Capacity | 2000 mAh; charged over USB | R, *unverified* |
| Low-battery threshold | 7.00 V | F |
| Battery sensing | divider ≈ 1/8.29 into UNO A3 (8.4 V → about 1.0 V); ELEGOO computes V = ADC × 0.0375 × 1.08 | F |
| 5 V regulator on the shield | rating not published | – |

## Controller board (ELEGOO UNO R3)

| | | Src |
|---|---|---|
| MCU | ATmega328P, 16 MHz, 5 V logic, 32 KB flash, 2 KB RAM | U |
| USB-serial chip | HT42B534 or CH340, depending on batch | W |
| Serial link | 9600 baud, JSON commands; the same UART also serves the camera module | F |
| Other | AVR watchdog enabled in ELEGOO's firmware | F |

## Board revisions

During a chip shortage ELEGOO swapped three parts. The chip names are printed
on the boards.

| Function | Original | Substitute | Src |
|---|---|---|---|
| Motor driver | DRV8835 | TB6612FNG | W |
| Gyro | MPU6050 | QMI8658C | W |
| USB-serial | HT42B534 | CH340 | W |

## Pin map (shield on the UNO)

| UNO pin | Function | Notes | Src |
|---|---|---|---|
| D2 | mode button | interrupt 0, falling edge | F |
| D3 | motor driver standby (STBY) | ELEGOO pulls it low (coast) when both speeds are 0 | F |
| D4 | RGB LED | 1 × WS2812-type ("NEOPIXEL") | F |
| D5 | right motor PWM | | F |
| D6 | left motor PWM | | F |
| D7 | right motor direction | HIGH = forward | F |
| D8 | left motor direction | HIGH = forward | F |
| D9 | IR receiver | NEC protocol | F |
| D10 | pan servo (Z axis, ultrasonic) | 500–2400 µs | F |
| D11 | tilt servo (Y axis, camera) | | F |
| D12 | ultrasonic ECHO | 5 V output | F |
| D13 | ultrasonic TRIG | | F |
| A0, A1, A2 | line sensors right, middle, left | ITR20001, analog | F |
| A3 | battery voltage | divider ≈ 1/8.29 | F |
| A4, A5 | I2C SDA, SCL | gyro | F |
| D0, D1 | serial | USB and the camera module | F |

## Modules

| Module | Details | Src |
|---|---|---|
| Motor driver | TB6612FNG or DRV8835; one PWM pin and one direction pin per side, plus standby | F, W |
| Gyro | MPU6050 or QMI8658C on I2C. ELEGOO reads the Z rate at 131 LSB per °/s (±250 °/s range), **negates it**, averages 100 samples at start-up as the bias, and ignores rates below 0.05 °/s | F, W |
| Ultrasonic | HC-SR04 type on the pan servo. ELEGOO stops listening after 15 ms (≈ 2.5 m) and treats < 20 cm as danger, < 25 cm as warning | F, B |
| Pan servo | SG90-class, 500–2400 µs for 0–180° | F, B |
| Camera | ESP32 module (reported as ESP32-WROVER) with its own Wi-Fi; talks to the UNO over the shared serial line; tilt servo on D11 | F, R |
| Line tracking | 3 × ITR20001 reflective sensors, analog; ELEGOO's line threshold is 950 / 1023 | F |
| IR | NEC receiver and remote; arrow, OK and 1–9 keys (codes in ELEGOO's `DeviceDriverSet.h`) | F |
| RGB LED | one addressable LED | F |
| Button | one mode button | F |

## Motor control in ELEGOO's firmware

| | | Src |
|---|---|---|
| PWM range used | 70–180 out of 255; never below 70 | F |
| Line-tracking base speed | PWM 80 | F |
| Turning | in place, with one side forward and one back | F |

ELEGOO never commands below PWM 70 (≈ 27 % duty). That suggests the
motors don't turn reliably below that: a real **dead zone** our firmware
should allow for. Measure it.

## Not published: measure on our car

| Quantity | Why we need it | How |
|---|---|---|
| Top speed at full and partial duty | speed estimate, emergency-brake distance | tape measure + phone video |
| Motor dead zone (lowest duty that moves the car) | low-speed control | raise the duty until the wheels turn, on the floor |
| Stopping distance and braking deceleration | emergency brake | brake from a known speed, measure the distance |
| Motor response time | speed estimate | video, or the ultrasonic against a wall |
| Left/right mismatch | driving straight | open-loop run with the gyro, or measure the drift |
| Mass and dimensions with the FireBeetle and power bank fitted | braking, collision outline | scales and a ruler |
| Battery capacity and run time | demo planning | time a full charge in use |
| Shield 5 V regulator current | powering the FireBeetle from the car | read the regulator's part number, or measure |
| Which chips our boards carry | firmware already handles both | read the chip markings |

## Sources

- **S:** [ELEGOO EU store, Smart Robot Car Kit V4.0 (With Camera)](https://eu.elegoo.com/products/elegoo-smart-robot-car-kit-v-4-0). The specs come from the product description in the store's product data.
- **F:** [ELEGOO's official V4.0 firmware](https://github.com/elegooofficial/ELEGOO-Smart-Robot-Car-Kit-V4.0-New) (`README.md`, `DeviceDriverSet.h/.cpp`, `MotionControl.h/.cpp`, `ApplicationFunctionSet.h`).
- **W:** [ELEGOO wiki, Read Me First](https://wiki.elegoo.com/Robots&Kits/ReadMeFirst): board-revision notice, read through search results; the page itself needs JavaScript.
- **R:** [elegoo-robot-car4 on PyPI](https://pypi.org/project/elegoo-robot-car4/) (camera module); [reseller listing](https://www.desertcart.nl/products/397176104-elegoo-smart-robot-toy-car-kits) (battery capacity).
- **B:** our project brief.
- **U:** standard Arduino UNO R3 figures.
