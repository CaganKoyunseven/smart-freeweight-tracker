# Smart Free Weight Tracker

An embedded telemetry module for barbells that automatically counts repetitions and measures lifting acceleration in real time. Built as an Embedded Systems term project.

## Hardware

| Component | Role |
|---|---|
| Arduino Mega (ATmega2560) | Microcontroller |
| MPU-6050 | 6-axis accelerometer / gyroscope |
| SSD1306 OLED (128×64) | Display |
| KY-040 Rotary Encoder | Target rep input |
| Buzzer | Audio feedback |

## How It Works

1. Rotate the encoder to set your target rep count, then press to start.
2. The MPU-6050 reads Z-axis acceleration at 20 Hz. A state machine detects the lift (UP) and descent (DOWN) phases via thresholds to count each rep.
3. If the weight is dropped too fast (acceleration spike > 2500 mg), the buzzer fires a warning pattern.
4. Each completed rep triggers a short confirmation beep and updates the display with current rep count, peak lifting acceleration, and interval time.
5. When the target is reached, a summary screen shows total reps, average rep interval, and total set duration.

## Display Layout

```
REP:        HDF:
  3           10

ACC: 1420mg
T: 2s
```

## Software

Written in **AVR C** — no Arduino framework. Custom TWI/I2C driver, Timer1-based millisecond counter, and a pixel-level SSD1306 renderer with a bitmap font.

Developed and tested on the [Wokwi](https://wokwi.com) online emulator.
