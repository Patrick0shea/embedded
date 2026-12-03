# Hardware check: FireBeetle ESP32 in the ELEGOO Smart Robot Car V4.0

**Question:** will the FireBeetle ESP32 (DFRobot DFR0478) work with the ELEGOO
Smart Robot Car V4.0 we have, in place of the car's Arduino UNO?

**Short answer: yes, with some wiring care.** The FireBeetle takes the UNO's
place and connects to the car's shield (the board stacked on the UNO) with
jumper wires. No soldering on the shield is needed. There are two ways to
build it:

| | [Minimum build](#minimum-build-power-bank) (recommended) | Full build |
|---|---|---|
| FireBeetle powered by | a USB power bank on the car | the car's 5 V, through a diode |
| Jumper wires | 11 | about 15 |
| Echo divider | 3 equal resistors (course kit) | 3 equal resistors, or 1 kΩ + 2 kΩ |
| Diode + 470 µF capacitor | not needed | needed |
| Bumper switches | left out | 2 microswitches (not in the kit) |
| Battery voltage reading | left out | 1 extra wire |
| Brown-out risk from the motors | none (separate supplies) | possible; the capacitor helps |

Three things could still stop it working. Each one can be checked with a
multimeter or during bring-up *before* anything is damaged:

1. **5 V signals into the ESP32.** ESP32 pins are 3.3 V parts and are not
   5 V tolerant (absolute max 3.6 V).
   - The ultrasonic echo is a 5 V signal: it **must** go through a divider.
   - The gyro's I2C lines might be pulled up to 5 V on the shield: measure
     them first.
2. **3.3 V signals into 5 V parts.** These work for most of the car. The one
   unknown is the motor direction lines (see below). Bring-up step 6 shows
   it straight away.
3. **Power dips.** Motor and servo current can brown-out the ESP32. A diode,
   a capacitor and a common ground fix this; the minimum build avoids it
   altogether. The ESP32 logs "Brownout detector was triggered" if one
   happens.

Everything about the car below comes from ELEGOO's own V4.0 firmware (pin map and
driver code). Everything about the FireBeetle comes from DFRobot's DFR0478
datasheet. See [Sources](#sources).

## What is on the car

The full kit specs, pin map and board revisions are in
[elegoo-v4-datasheet.md](elegoo-v4-datasheet.md).

| Part | Chip | UNO pin | Signal | OK at 3.3 V? |
|---|---|---|---|---|
| Motor driver, right PWM / dir | TB6612FNG *or* DRV8835 | D5 / D7 | in | yes¹ |
| Motor driver, left PWM / dir | ″ | D6 / D8 | in | yes¹ |
| Motor driver standby | TB6612FNG only | D3 | in | yes |
| Ultrasonic TRIG | HC-SR04 type | D13 | in | usually² |
| Ultrasonic ECHO | ″ | D12 | **5 V out** | **no: needs a divider** |
| Pan servo (Z axis) | SG90 | D10 | in, 500–2400 µs | usually² |
| Gyro | MPU6050 *or* QMI8658C | A4 SDA / A5 SCL | I2C, open drain | **measure pull-ups** |
| Battery sense | divider ≈ 1/8.3 | A3 | ≈ 1.0 V at 8.4 V | yes |
| Tilt servo, RGB LED, IR receiver, line sensors, button | – | D11, D4, D9, A0–A2, D2 | – | not used |
| Power | 2× 18650 (7.4–8.4 V) → 5 V on the shield | 5V, GND | – | – |

¹ TB6612FNG logic inputs count anything above about 2 V as high, so 3.3 V is
fine. The shield drives each motor with only **one** direction pin, so it must
make the second H-bridge input itself, probably with an inverter. If that
inverter is a 5 V CMOS logic chip, it may need about 3.5 V to see a "high". The
symptom: a side that turns only one way. Bring-up step 6 catches it. The fix is a
small level-shifter board on the two direction lines.

² The trigger and servo signal are read by 5 V parts that normally accept
3.3 V. If one doesn't respond, the same level shifter fixes it.

**Board revisions.** ELEGOO shipped the V4.0 shield with different chips when
some were out of stock:

- motor driver: TB6612FNG or DRV8835;
- gyro: MPU6050 or QMI8658C.

The firmware handles all of these. The gyro is detected at start-up, and both
motor drivers are driven the same way. The chip names are printed on the board.

## FireBeetle pins: what to use and what to avoid

DFR0478 label → ESP32 GPIO (from the DFRobot datasheet):

| Label | GPIO | Use? |
|---|---|---|
| D0 / D1 (RX/TX) | 3 / 1 | **No**: USB serial console (host link, logs) |
| D2, D3, D4 | 25, 26, 27 | yes |
| **D5, D6** | **9, 10** | **No: wired to the flash chip; using them crashes the board** |
| D7 | 13 | yes |
| D8 | 5 | avoid: boot strapping pin |
| D9 | 2 | avoid: strapping pin + on-board LED |
| IO0 | 0 | avoid: boot button / strapping |
| A0, A1, A2, A3 | 36, 39, 34, 35 | **inputs only**, no pull-ups (fine for echo, battery) |
| A4 | 15 | avoid: strapping pin |
| SCK, MOSI, MISO | 18, 23, 19 | yes |
| SDA, SCL | 21, 22 | yes (I2C) |
| BCLK | 14 | avoid: outputs a signal at boot |
| MCLK | 12 | **avoid: strapping pin that sets the flash voltage; can stop it booting** |
| DO, DI, LRCK | 4, 16, 17 | yes |

That leaves enough clean pins for everything the car needs.

## Wiring (full build)

For the minimum build, see [Minimum build](#minimum-build-power-bank) below.

Take the UNO out. The shield's header pins that used to go into the UNO
are now free; push the female ends of the jumper leads onto them.

| Signal | Shield (old UNO pin) | FireBeetle pin | GPIO | Notes |
|---|---|---|---|---|
| Left PWM | D6 | D2 | 25 | |
| Right PWM | D5 | D3 | 26 | |
| Left direction | D8 | D4 | 27 | HIGH = forward |
| Right direction | D7 | D7 | 13 | HIGH = forward |
| Motor standby | D3 | LRCK | 17 | held HIGH (TB6612 only; harmless on DRV8835) |
| Ultrasonic TRIG | D13 | DI | 16 | |
| Ultrasonic ECHO | D12 | A2 | 34 | **through the divider below** |
| Pan servo | D10 | DO | 4 | |
| Gyro SDA | A4 / SDA | SDA | 21 | check pull-ups first |
| Gyro SCL | A5 / SCL | SCL | 22 | check pull-ups first |
| Battery sense | A3 | A3 | 35 | ≈ 1 V, safe |
| Left bumper switch | – | SCK | 18 | other side of the switch to GND |
| Right bumper switch | – | MISO | 19 | other side of the switch to GND |
| Scope / timing pin | – | MOSI | 23 | for the timing evidence |
| 5 V | 5V | VCC | – | through a Schottky diode, see Power |
| Ground | GND | GND | – | **must** be connected |

This is exactly what `main/hal_board.c` uses.

### Echo divider (required)

```
shield D12 (ECHO, 5 V) ──[ 1 kΩ ]──┬── FireBeetle A2 (GPIO 34)
                                   │
                                [ 2 kΩ ]
                                   │
                                  GND
```

5 V × 2/3 ≈ 3.3 V. Any 1:2 pair works: 10 k/20 k, or 2.2 k/3.3 k (3.0 V).

### I2C pull-ups (measure first)

With the car switched on, the UNO removed and the FireBeetle *not* connected,
measure SDA and SCL to GND:

- **about 3.3 V or less:** fine, wire them straight across;
- **about 5 V:** the shield pulls them up to 5 V. Don't connect them
  directly. Put a 4-channel I2C level-shifter board (BSS138 type, 3.3 V side /
  5 V side) between the FireBeetle and the shield. It can also carry the two
  motor direction lines if those turn out to need it.

## Power (full build)

The [minimum build](#minimum-build-power-bank) avoids all of this with a
power bank. The 2S battery feeds the shield, which makes 5 V for the logic, the sensors
and the servo. The UNO used to draw its power from there; now the FireBeetle
will.

- **5 V to the FireBeetle's VCC pin, through a Schottky diode** (anode on the
  shield, band towards the FireBeetle). DFRobot rates the FireBeetle input at
  3.3–5 V. The diode stops the car's 5 V and the laptop's USB 5 V from
  fighting when the USB cable is plugged in. Don't plug a LiPo into the
  FireBeetle as well (DFRobot says to leave the battery input unused if VCC
  powers the board).
- **Common ground** between the FireBeetle and the shield, always.
- **470 µF electrolytic + 100 nF** across VCC and GND near the FireBeetle.
  Motor starts and servo moves pull the 5 V rail down, and Wi-Fi transmit
  bursts add up to about 0.5 A on the 3.3 V side.
- Still seeing brown-outs ("Brownout detector was triggered" in the log)? Give the
  servo its own 5 V supply, or lower the motor PWM rate of change.
- **On the bench:** USB alone can power the FireBeetle, as long as GND goes to
  the car and the car's battery is on for the motors. The diode keeps this
  safe.

## Minimum build (power bank)

This is the simplest and cheapest set-up, and the one to start with. The
FireBeetle runs from its own USB power bank, and the car's battery runs only
the car. The two boards share **ground** and the signal wires, but no power
wire.

```
 USB power bank ──USB cable──► FireBeetle USB socket
                                  │
                                  ├── GND ──────────────── shield GND
                                  └── 10 signal wires ──── shield (table below)

 car battery ──► shield ──► its own 5 V: motors, servo, ultrasonic, gyro
```

Why it is better than feeding the FireBeetle from the car:

- **No brown-outs.** Motor starts and servo moves can't pull down the
  ESP32's supply, so no capacitor is needed.
- **No diode, no back-feeding.** The power bank and the laptop plug into
  the same USB socket, so only one of them can be connected at a time.
- **Same as the bench.** On the desk the laptop's USB powers the board;
  on the floor the power bank does. The wiring doesn't change.

### What you need

| Item | Notes |
|---|---|
| 11 female-to-female jumper wires | course kit |
| 3 resistors of the same value, 1–10 kΩ | course kit; for the echo divider |
| USB power bank | any phone power bank; see the gotchas below |
| Short USB cable for the FireBeetle | the DFR0478 has a micro-USB socket; check yours |
| Tape or velcro | to fix the power bank low and central on the chassis |

### Wiring (minimum)

| Signal | Shield (old UNO pin) | FireBeetle pin | GPIO |
|---|---|---|---|
| Ground | GND | GND | – |
| Left PWM | D6 | D2 | 25 |
| Right PWM | D5 | D3 | 26 |
| Left direction | D8 | D4 | 27 |
| Right direction | D7 | D7 | 13 |
| Motor standby | D3 | LRCK | 17 |
| Ultrasonic TRIG | D13 | DI | 16 |
| Ultrasonic ECHO | D12 | A2 | 34, **through the divider** |
| Pan servo | D10 | DO | 4 |
| Gyro SDA | A4 / SDA | SDA | 21 |
| Gyro SCL | A5 / SCL | SCL | 22 |

The divider uses three equal resistors, R. One goes in series, and two in
series go to ground: 5 V × 2R/3R ≈ 3.3 V.

```
shield D12 (ECHO, 5 V) ──[ R ]──┬── FireBeetle A2 (GPIO 34)
                                │
                              [ R ]
                                │
                              [ R ]
                                │
                               GND
```

Do **not** connect the shield's 5V pin to the FireBeetle in this set-up.

### Left out, and what that means

- **Bumpers.** The two bumper pins have internal pull-ups, so with nothing
  connected they read "not pressed". The firmware runs unchanged; skip
  bring-up step 5. The ultrasonic is the main obstacle sensor anyway, and a
  bumper only reacts after contact.
- **Battery voltage wire.** The battery voltage in the boot log is
  meaningless without it, so ignore it. Check the pack with a multimeter
  instead.
- **Diode and capacitor.** Not needed: the boards no longer share a supply.

### Power bank gotchas

- **Auto switch-off.** Many power banks turn themselves off when the
  current is low, below roughly 50–100 mA. The ESP32 usually draws more than
  that, especially with Wi-Fi on. If the board keeps dying after
  about 30 s, use a bank with an "always on" or low-current mode (often a
  double press of its button), or a different bank.
- **Plugging in resets the board.** Swapping from the laptop to the power
  bank is a power cycle, so the firmware starts again from boot.
- **Common ground is essential.** Without the GND wire none of the signals
  work, and floating grounds can damage pins.
- **Weight.** A phone power bank adds 100–200 g to the car's ~1.1 kg. That
  slightly lowers acceleration and braking, so measure top speed and
  stopping distance with the power bank fitted.

## Measure before connecting

With the car switched on, the UNO removed and nothing else attached:

| Measure (to GND) | Expect | If not |
|---|---|---|
| Shield 5V pin | 4.8–5.2 V | charge or check the battery and switch |
| SDA, SCL | ≤ 3.3 V | ≈ 5 V → level shifter (see above) |
| A3 | ≈ battery voltage ÷ 8.3 (0.9–1.0 V) | > 3.3 V → do **not** connect to A3 |
| D12 (echo), idle | 0 V | – |

## Bring-up order

Wire the car up a few parts at a time and use the normal firmware and its
USB console. `hal_board.c` never aborts on a missing part, so the board boots
at every step and its boot log says what it found.

```bash
idf.py build flash monitor
```

After boot the firmware calibrates the gyro for 2 s (keep the car still).
It then prints a telemetry line five times a second
(`T t=... v=... yaw=... free=... duty=...`). Console commands: `stop`,
`straight <m> <speed>`, `square <side_m> [speed]`, `go <speed>`,
`drive <speed> <heading_deg> [rel|abs]`.

| Step | Wire up | Do | Expect |
|---|---|---|---|
| 1 | FireBeetle on USB only | flash, watch the boot log | boots, logs "no gyro found", telemetry running |
| 2 | + GND, SDA/SCL (full build also: 5 V via diode, A3) | reset, then turn the car 90° **left** by hand | log names the gyro (MPU6050 or QMI8658C); `yaw` rises to about +90; full build: battery voltage in the log |
| 3 | + TRIG, ECHO (through the divider) | hold a box 20–50 cm in front of the sensor | `free=` drops to about that distance (4.00 means nothing within 2 m) |
| 4 | + servo | power up | the servo turns the sensor straight ahead |
| 5 | + bumpers (full build only) | press each one | telemetry shows `BUMPER` |
| 6 | + motor lines, **wheels in the air** | `drive 0 90 rel`, then `drive 0 -90 rel` | first: left wheels backward, right forward; then the opposite. Each runs ~0.5 s, then the lost-link stop brakes it |
| 7 | car on the floor, 1 m clear | `straight 0.5 0.25` | drives ~0.5 m straight and stops |
| 8 | wall or box 2 m ahead | `square 0.5 0.25` | a 0.5 m square, then drives on and the emergency brake stops it short of the obstacle |

If a step doesn't behave:

- **Step 2: `yaw` goes negative** when turned left: flip `GYRO_SIGN` in
  `hal_board.c`.
- **Step 6: a side turns only one way:** the 3.3 V direction problem; put a
  level shifter on the direction lines.
- **Step 6: a side turns the wrong way:** swap that motor's two wires on the
  shield.
- **Pan direction:** with the sweep switched on (`car_config_sweep(c, 1)` in
  `car_config_default()`), the +30° step must point the sensor **left**. If
  it doesn't, set `SERVO_SIGN` to `-1.0f` in `hal_board.c`.

Last, measure the car's real top speed and stopping distance, with a tape
measure and a phone video at a few speeds. Update `v_max`, `tau_motor_s` and
`brake_decel` in `car_config_default()`: the emergency brake relies on them.

## Plan B: keep the UNO as an I/O board

If the level shifting turns out to be painful, the UNO can stay on the shield
and take motor and sensor commands from the FireBeetle over a serial link.
That needs only one divider, on the UNO's TX line. It is **not recommended**:

- the project spec wants the real-time control on the FireBeetle;
- every emergency stop would then wait on a serial round trip.

## Not verified here

- **Which chips your shield has.** Read the chip names on the board. The
  firmware handles both versions either way.
- **The shield's internals.** ELEGOO's code doesn't show the regulator
  current rating, how the second direction input is made, or where the I2C
  pull-ups go. The measurements and bring-up steps above cover each of these.
- **The camera module** (ESP32-WROVER on the V4.0): out of scope here. It can
  stay powered from the shield and talk to the laptop over its own Wi-Fi.

## Sources

- ELEGOO V4.0 firmware, pin map and drivers: [elegooofficial/ELEGOO-Smart-Robot-Car-Kit-V4.0-New](https://github.com/elegooofficial/ELEGOO-Smart-Robot-Car-Kit-V4.0-New) (`README.md`, `DeviceDriverSet.h/.cpp`, `MotionControl.cpp`)
- ELEGOO note on TB6612/QMI8658C board variants: [wiki.elegoo.com, Read Me First](https://wiki.elegoo.com/Robots&Kits/ReadMeFirst)
- FireBeetle ESP32 pins and power: [DFRobot DFR0478 wiki](https://wiki.dfrobot.com/FireBeetle_ESP32_IOT_Microcontroller(V3.0)__Supports_Wi-Fi_&_Bluetooth__SKU__DFR0478) and its [datasheet](https://dfimg.dfrobot.com/wiki/19339/DFR0478_firebeetle-esp32-board_datasheet_v1.0.pdf)
- QMI8658C registers (WHO_AM_I 0x05, CTRL1 0x02, CTRL3 0x04, CTRL7 0x08, GZ 0x3F/0x40, 128 LSB/dps at ±256 dps): [QST QMI8658C datasheet](https://files.waveshare.com/upload/5/5f/QMI8658C.pdf)
