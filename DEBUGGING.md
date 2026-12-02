# SpeedSync: debugging notes

Notes from the 2 December 2026 session on `simplerpmcorrection.ino`.

## Hardware

| Part | Detail |
|---|---|
| Controller | ESP32 DevKit (CP2102 USB-serial), Arduino-ESP32 core 4.0.0 |
| Motor driver | L298N dual H-bridge |
| Motors | 2 × TT yellow gear motor (1:48) |
| Wheels | 65 mm diameter, about 20.4 cm per revolution |
| Encoders | 2 × LM393 IR slot sensor, 20-slot disk on each wheel |
| Third wheel | Swivel caster |

### Current pin map

| Function | GPIO |
|---|---|
| Left motor ENA / IN1 / IN2 | 14 / 27 / 26 |
| Right motor ENB / IN3 / IN4 | 25 / 33 / 32 |
| Left encoder D0 | **19** |
| Right encoder D0 | **18** (was 13, see problem 1) |

Each sensor module's VCC goes to 3V3, and its GND must share ground with the ESP32 and the L298N.

## Original symptoms

1. The left wheel ran slower than the right, so the car pulled to the left.
2. The values on the web page looked wrong.
3. Later, with the first rewrite, the left wheel stopped completely when speed sync was on.

## Problems found and how they were fixed

### 1. The right encoder was never read (main cause of the left pull)

The right sensor's wire was meant to go to GPIO 13, but no signal ever reached that pin. The sensor itself worked (its LED blinked), and the pin always read HIGH because of its internal pull-up.

Because of this, the controller believed the right wheel never moved. It treated the left wheel as "ahead" and kept cutting its power:
- **Original code:** the correction was weak, so the left wheel only ran slower.
- **First rewrite:** the correction was stronger, so it cut the left motor to PWM 111, where it stalled.

**How it was found:** single-motor tests, hand-turning each wheel, and a temporary firmware scanner that logged level changes on every free GPIO. The right sensor worked on GPIO 18 and 19, and nothing ever registered on GPIO 13.

**Fix:** moved the right sensor to **GPIO 18**. A broken jumper wire on the left sensor also came up during the session (it only made contact while being handled). It was replaced, and the left sensor is on **GPIO 19**.

### 2. The left encoder counted every slot twice

One hand-turned revolution gave 40 counts instead of 20. LM393 modules have no hysteresis, so the output chatters at each slot edge, and ESP32 "RISING" interrupts can also fire on falling edges. The original 500 µs debounce let the extra edges through, which doubled the displayed RPM.

**Fix:**
- Interrupts now fire on `CHANGE`, and a slot is counted only on a real LOW→HIGH transition.
- The LOW phase before the rise must last at least 1.5 ms (`MIN_LOW_US`), and successive counts must be at least 2 ms apart (`DEBOUNCE_US`).
- Verified: one hand revolution now gives 20–22 counts on both wheels, with exactly 2 raw edges per slot.

### 3. The sync controller could not hold a correction

The original code computed the correction from the current RPM difference only, and set it to zero inside an ±8 RPM band. As soon as the correction brought the wheels close, it switched off and the slow wheel fell behind again. On top of that, with 20 slots and a 300 ms window, one pulse equals 10 RPM, so the tolerance was smaller than one measurement step.

**Fix:** a PID controller on **distance** (pulse counts) instead of instantaneous RPM, running every 50 ms:

```
posError   = motionDir * (odoLeft - odoRight)   // + = left ahead in the direction of travel
correction = KP*posError + integral + KD*rate(posError)
left  PWM  = base - correction
right PWM  = base + correction
```

- **P on distance** acts like integral control on speed, so a permanent motor mismatch is corrected with no steady drift.
- **D (Kd)** damps the left/right see-saw. Without it, backward runs swung by up to ±6 pulses.
- **The I term is learned separately for forward and backward** (`learnedTrim[]`) and kept between runs.
- Current defaults: `KP = 4`, `KI = 3`, `KD = 0.8`, `MAX_CORRECTION = 60`. All three gains can be changed live from the web page.

### 4. Forward then backward did not retrace the path

The encoders count pulses but can't tell direction. Two things went wrong when switching from FORWARD to BACKWARD:
- The motors reversed instantly while the wheels were still spinning at about 320 RPM, and each wheel stopped and reversed at a slightly different rate.
- The pulses counted while the wheels coasted after a direction change were treated as travel in the new direction, and the counts reset at every start.

**Fix:**
- **Braking:** on STOP or a direction change, the L298N's fast-stop mode (EN high, both inputs HIGH) stops both wheels. The new direction starts only after both have been still for 150 ms.
- **Signed odometry:** pulses are credited to the direction the wheel is actually turning, including while coasting, and accumulate across runs. The backward run therefore corrects the heading error left by the forward run.
- **RESET HEADING button** sets the reference after placing the car somewhere new. Motor tests reset it automatically.

### 5. Motors would not start below about PWM 170

At 20 kHz PWM, the L298N (a slow bipolar driver) wasted much of the supply voltage, and the motors stayed stalled up to about PWM 170.

**Fix:** PWM frequency lowered to **1 kHz**. The motors now start at about PWM 90 with no load, and about 110 on the floor. The trade-off is an audible hum from the motors.

### 6. The car wiggled when starting

The ramp started at PWM 0, so for about 1.5 s the motors hummed without moving, and then one wheel broke free before the other.

**Fix:** the ramp now jumps straight to `START_PWM = 85`. This partly fixed it; see suggestion 1.

### 7. Smaller issues fixed

- **Encoder counters were read unsafely:** `noInterrupts()` isn't reliable on a dual-core ESP32. The counters are now read under a `portMUX` spinlock.
- **RPM readings jumped in 10 RPM steps:** RPM now comes from the time between pulses (edge-to-edge timing). It's used for display only, not for control.
- **Lowering the speed slider did nothing while running:** the PWM ramps toward the base value in both directions now.
- **Saturation:** when one side would go past PWM 255, both sides shift down so the left/right difference is kept.
- **Web page:** three `<div class="card">` tags were never closed, so the cards nested inside each other. The slider showed 150 after every reload whatever the real setting.
- **Encoder-fault detection:** if one wheel falls 2 revolutions behind, sync turns off for that run and the page shows **ENCODER FAULT**, instead of stalling the good wheel.

## Web interface (http://192.168.4.1, Wi-Fi "SpeedSync")

- **Live readings:** RPM and speed (cm/s) per wheel, PWM output, correction, heading error, encoder totals, and status (RUNNING / BRAKING / TESTING / STOPPED, plus ENCODER FAULT).
- **Driving:** FORWARD, BACKWARD, STOP, and a base PWM slider.
- **Speed sync toggle:** unticked gives both motors the same PWM with no correction.
- **TEST LEFT / TEST RIGHT:** runs one motor only, holding full power for 3 s after the ramp.
- **Tuning:** Kp, Ki and Kd, changed live.
- **RESET HEADING.**

### Serial log (115200 baud, USB)

While running, the board prints one line every 0.5 s (every 0.1 s while braking):

```
trimF= 4.8 trimB= 6.3 BWD pwmL=140 pwmR=160 pulsesL=101 pulsesR=99 err=1 corr=10 rpmL=209.7 rpmR=210.7
```

When stopped, it prints `IDLE totalL=… totalR=… rawEdgesL=… rawEdgesR=…` whenever a count changes. That's useful for the "turn the wheel one revolution by hand, expect 20" check.

> **Note:** opening the serial port with a tool that drives DTR/RTS (plain `cat` / `stty`, `arduino-cli monitor`) can hold the ESP32 in reset. This session used a pyserial logger with DTR and RTS forced off.

## Current state

- Wheels lifted, forward and backward: wheels stay within ±2–3 pulses of each other during a run, and the heading stays within ±2 pulses across repeated forward/backward runs.
- On the floor:
  - Forward drives straight.
  - Backward still tends to turn left.
  - In 6 of 7 floor runs, the left wheel finished 2–5 pulses ahead in the direction of travel. That's roughly 10–20° of turn per run.
  - **Resolution limit:** one pulse is about 1 cm of wheel travel, or about 4° of car rotation. Heading can't be held more precisely than about ±1 pulse with 20-slot disks.

## Suggestions for future fixes

### Software (next steps, in order)

1. **Kick-start.**
   - On the floor the wheels need about PWM 110 to start, but the ramp starts at 85, so whichever wheel breaks free first gets a head start. In one backward run the left wheel led 15 to 11 at the first reading.
   - Fix: a short burst (for example PWM 140 for about 150 ms) on both motors, then the normal ramp.
2. **Save the learned balance (`learnedTrim`) to flash** with `Preferences` (NVS).
   - Floor runs are short (1.5–2 s), so the learned balance only builds up a little each run, and it resets at every power-up.
   - Saving it, for example after each run, lets it keep improving across runs and power cycles.
3. **Settle before stopping.**
   - Short runs end while the controller is still correcting, and the imbalance at that moment becomes the car's turn.
   - Options: a short sync-only ramp-down before braking, or ramping the speed down rather than braking hard.
4. **Faster or sharper heading measurement.**
   - With 1-pulse resolution and a 50 ms loop, the P term reacts in steps.
   - Using the time between pulses to estimate a fractional position would allow a smoother, higher gain.
5. **Use the ESP32 hardware pulse counter (PCNT)** with its glitch filter, instead of one interrupt per edge.
   - The left sensor produced thousands of interrupts per revolution when turned slowly by hand, before its wire was replaced.
6. **Clean up the debug output.** Put the serial logging and the IDLE/raw-edge diagnostics behind a `#define DEBUG` once the car is tuned.

### Hardware

1. **Caster wheel:** a swivel caster flips 180° on every direction change and shoves the car sideways, which the encoders can't see. Test by pre-turning the caster to point backward before pressing BACKWARD. If that fixes it, consider a fixed ball caster.
2. **Add a gyro / IMU (for example MPU6050 or BNO055).** Encoders only measure wheel rotation. A gyro measures the car's actual rotation, including wheel slip and the caster shove, and is the most reliable way to drive straight.
3. **Higher-resolution encoders** (more slots, or magnetic quadrature encoders on N20/TT motors). These also give direction.
4. **Replace the L298N with a TB6612FNG or DRV8833.** These waste much less voltage than the L298N's 2–3 V drop and work well at 20 kHz, so the motors would be silent and have more torque at low speed.
5. **Clean up the LM393 signals:** a 10–100 nF capacitor from D0 to GND, or a Schmitt trigger buffer (74HC14), and tune each module's potentiometer for a clean switch.
6. **Wiring:**
   - Use fresh jumper wires; two broken or misplaced jumpers caused most of today's confusion.
   - Check GPIO 13's header and breadboard row before using that pin again.
   - Keep a common ground between the ESP32, the L298N and the sensors.
7. **Battery:** check the motor battery voltage under load. A sagging supply makes start-up uneven between the two motors.

## Repository status

- Commit `5243919` ("fix: reliable left/right speed sync and web UI") is on branch `fix/speed-sync`.
  - Pushing it failed with 403: GitHub account `aldidas` has no write access to `FaizAkab/simplerpmcorrection`.
  - Options: get added as a collaborator, or fork the repo and open a pull request.
- Not committed yet:
  - Braking and signed odometry.
  - Kd damping.
  - Per-direction learned balance.
  - `KP` = 4, `KI` = 3.
  - This document.
- The ESP32 currently runs the latest version, which includes everything uncommitted above.
