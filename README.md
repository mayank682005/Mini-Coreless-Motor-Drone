# Mini Coreless Motor Drone (Arduino Flight Controller)

A DIY mini quadcopter built around coreless brushed motors, an MPU6050 gyroscope, an nRF24L01 radio link and an Arduino. The firmware runs a **rate-mode (acro) PID controller** at 250 Hz and drives four motors through MOSFET PWM outputs.

> **Project status: work in progress.** The hardware and control loop work, but the PID gains are **not yet tuned**. On takeoff the drone currently climbs at an angle and crashes. See [Known Issues](#known-issues) and [Tuning Guide](#tuning-guide).

---

## Features

- Rate-mode PID control on roll, pitch and yaw
- MPU6050 gyro with startup offset calibration (2000 samples)
- nRF24L01 2.4 GHz radio receiver
- 250 Hz fixed control loop (4 ms)
- X-frame motor mixing
- Throttle cut-off and PID reset when throttle is low
- Integral windup limiting and output clamping

## Hardware

| Part | Notes |
|------|-------|
| Microcontroller | Arduino Nano (ATmega328P, 5 V / 16 MHz) |
| Motor driver | Hand-soldered perfboard: one N-channel MOSFET per motor, 10 kΩ gate pull-down, M7 flyback diode |
| IMU | MPU6050 (I2C address `0x68`) |
| Radio | nRF24L01 (CE = D7, CSN = D8) |
| Motors | 4x coreless brushed motors (via MOSFETs) |
| Battery | 1S LiPo |
| Frame | DIY X-frame made from PVC pipe |

### Pin Mapping

| Function | Pin |
|----------|-----|
| Motor 1 PWM | D9 |
| Motor 2 PWM | D10 |
| Motor 3 PWM | D5 |
| Motor 4 PWM | D6 |
| Status LED / enable | D3 |
| nRF24 CE / CSN | D7 / D8 |
| MPU6050 SDA / SCL | A4 / A5 |

### Motor Layout (X frame, top view)

```
   Front
M3 (D5)   M2 (D10)
     \   /
      \ /
      / \
     /   \
M4 (D6)   M1 (D9)
   Back
```

> Verify this against your own build. Motor positions and spin directions must match the mixer in the code.

## Build Photos

![Assembled drone](images/drone-top.jpg)
*PVC pipe frame, four coreless motors, Arduino Nano with MPU6050 glued on, battery held with rubber bands.*

![Motor driver board](images/motor-driver.jpg)
*Hand-soldered MOSFET motor driver (MOSFET, 10 kΩ gate pull-down and M7 flyback diode per channel).*

![Motor driver circuit](images/motor-driver-circuit.jpg) MOSFET motor driver (MOSFET(AO3400), 10 kΩ gate pull-down and M7(1N4007) flyback diode per channel).*

## Software

### Dependencies

- [RF24](https://github.com/nRF24/RF24) library
- `Wire` and `SPI` (included with Arduino)

### Setup

1. Install the RF24 library from the Arduino Library Manager.
2. Open the sketch and upload it to your board.
3. Keep the drone **still and level** when powering on, as the gyro is calibrated at startup.
4. Set the transmitter throttle to minimum. The controller waits for a low-throttle signal before arming.

### Radio Packet

The transmitter must send this structure:

```cpp
struct datapack {
  uint8_t  toggle;
  uint16_t throttle;   // ~1000-2000
  uint16_t yaw;        // ~1000-2000, centre 1500
  uint16_t pitch;      // ~1000-2000, centre 1500
  uint16_t roll;       // ~1000-2000, centre 1500
  uint16_t pot;
};
```

Radio address: `0xE8E8F0F0E1`

## Transmitter (Controller)

The transmitter is a second Arduino with an nRF24L01 module, two joysticks, a switch and a button. It sends the `datapack` shown above to the drone.

![Transmiter](transmitter/transmiter.jpeg) Radio Transmiter using NRF24 radio module).*

### Transmitter Wiring

| Function | Pin |
|----------|-----|
| nRF24 CE / CSN | D9 / D10 |
| Throttle | A3 |
| Yaw | A1 |
| Pitch | A2 |
| Roll | A6 |
| Toggle (AUX1) | D5 (pull-up) |
| Switch (AUX2) | D3 (pull-up) |

### Transmitter Code

Calibrate the `lower`, `middle` and `upper` values in `loop()` for your own joysticks. Read each axis with `analogRead` and note the values at both ends and at the centre. Flip `true` to `false` for any stick that moves the wrong way.

```cpp
#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>

const uint64_t pipeOut = 0xE8E8F0F0E1LL;
RF24 radio(9, 10);

struct datapack {
  uint8_t  toggle;
  uint16_t throttle;
  uint16_t yaw;
  uint16_t pitch;
  uint16_t roll;
  uint16_t pot;
} __attribute__((packed));

datapack data;

// Maps a raw joystick reading to outMin..outMax, with the calibrated middle at outMid
int mapJoy(int val, int lower, int middle, int upper, bool reverse,
           int outMin, int outMid, int outMax)
{
  val = constrain(val, lower, upper);
  int out;
  if (val < middle) out = map(val, lower, middle, outMin, outMid);
  else              out = map(val, middle, upper, outMid, outMax);
  if (abs(out - outMid) < 8) out = outMid;               // small deadband
  return reverse ? (outMin + outMax - out) : out;
}

void setup()
{
  radio.begin();
  radio.openWritingPipe(pipeOut);
  radio.setPALevel(RF24_PA_LOW);
  radio.stopListening();

  pinMode(5, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP);
}

void loop()
{
  data.throttle = mapJoy(analogRead(A3), 13, 524, 1015, true, 1030, 1515, 2000);
  data.yaw      = mapJoy(analogRead(A1), 50, 505, 1020, true, 1000, 1500, 2000);
  data.pitch    = mapJoy(analogRead(A2), 12, 544, 1021, true, 1000, 1500, 2000);
  data.roll     = mapJoy(analogRead(A6), 34, 522, 1020, true, 1000, 1500, 2000);
  data.toggle   = !digitalRead(5);
  data.pot      = digitalRead(3) ? 2000 : 1000;

  radio.write(&data, sizeof(data));
  delay(4);
}
```

The radio settings (address and default data rate) must match the drone. The throttle minimum is sent as 1030 so the drone's arming check (throttle between 1020 and 1050) passes with the stick down.

## How It Works

1. Read gyro rates (deg/s) and subtract the calibration offset.
2. Convert stick inputs to desired rates: `desired = 0.15 * (stick - 1500)`.
3. Compute the error and run a PID per axis.
4. Mix throttle and PID outputs into four motor values.
5. Constrain the motor values, then map 1000-2000 to 0-255 PWM.
6. Wait until 4 ms have passed, then repeat.

### Default PID Gains

| Axis | P | I | D |
|------|-----|-----|------|
| Roll | 0.6 | 3.5 | 0.03 |
| Pitch | 0.6 | 3.5 | 0.03 |
| Yaw | 2 | 12 | 0 |

**These are placeholder values from a larger drone and are not suited to a mini coreless build.**

## Known Issues

The drone lifts off tilted and crashes. Likely causes, in order of what to check:

1. **PID gains not tuned for this airframe.** Coreless motors on a tiny frame respond much faster than the gains assume.
2. **Serial printing slows the loop.** Printing at 9600 baud blocks the loop, so the real loop rate is far below 250 Hz while the PID math assumes 4 ms. Remove the prints or print rarely.
3. **Gyro axis or sign mismatch.** If the sensor is rotated or mounted differently, a correction pushes the wrong way and the drone tips over.
4. **Motor order or spin direction wrong.** A swapped motor or a wrong propeller direction causes a constant tilt at takeoff.
5. **Uneven motors.** Weak or worn coreless motors, or a mix of CW and CCW motors with different thrust, produce a steady lean.
6. **Low-pass filter too slow.** The gyro filter is set to 10 Hz, which adds lag. Try a higher bandwidth.
7. **Unequal PWM frequencies.** Pins 5/6 and 9/10 use different timers on the ATmega328P.
8. **No failsafe.** If the radio drops, the last command stays active.

## Tuning Guide

**Safety first:** remove the propellers for all bench tests. Tune over a soft surface or on a tether.

1. **Bench test.** Check each motor responds to the right stick direction. Tilt the drone by hand and confirm the motors on the *low* side speed up.
2. **Fix the loop first.** Remove serial prints and confirm the loop really runs at 250 Hz.
3. **Zero I and D.** Set `I = 0` and `D = 0`, and start with a low `P` (try 0.2).
4. **Raise P** slowly until the drone resists tilting but starts to oscillate fast, then reduce it by about 20-30%.
5. **Add D** in small steps to damp the oscillation. Stop if the motors get noisy or hot.
6. **Add I** slowly (start around 0.5-1) to remove drift and hold attitude. Too much I causes slow wobble.
7. **Tune yaw last.** It usually needs a higher P and a lower I than roll and pitch.

Change one value at a time and note what happened. Keep a log in this repository.

## Planned Improvements

- [ ] Failsafe on radio signal loss
- [ ] Remove serial printing from the control loop
- [ ] Configure the MPU6050 once in `setup()`
- [ ] Faster gyro filter and re-tuned gains
- [ ] Low-battery cut-off
- [ ] Angle (self-level) mode using an accelerometer
- [ ] Matching PWM frequencies on all motors

## Safety

Even a mini drone can injure eyes and fingers.

- Always remove the propellers when testing or programming.
- Wear eye protection when testing with propellers fitted.
- Do not fly near people, pets or fragile objects.
- Disconnect the battery when not in use.

## Contributing

Suggestions, tuning values and pull requests are welcome, especially from anyone who has tuned a similar coreless build.

## License

Add a license of your choice (for example MIT) before publishing.
