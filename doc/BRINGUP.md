# Bring-up: testing the PCB

The firmware and viewer that check each connected part of a PCB. Building and flashing:
[README](../README.md), "Build and flash".

## PicoA bring-up (`picoA_bringup` + `pc/bringup`) — working on the PCB

- **HM0360 / Arducam B0319 camera:** the robot's camera driver (`drivers/camera.c`),
  streamed over USB: **160×120, Sub4, no binning**, exposure set by the driver.
  Binning gives stripes and isn't used ([notes](archive/CAMERA_STRIPES_TODO.md)).
- **VL53L8CX ToF:** working **8×8** ranging over SPI0; default **10 Hz**, up to four
  targets per zone. LPn is not wired to the Pico—the Pololu carrier holds it high.
- **OPT4048 color sensor:** I2C0 0x44 (GP4/5, 400 kHz), auto-range, 100 ms per
  channel (~2.5 complete samples/s). Only coherent, CRC-checked cycles are shown:
  lux, CIE xy/XYZ (datasheet example matrix, not board-calibrated), approximate
  color swatch and raw channel counts.
- **Shared browser viewer:** camera, ToF matrix and OPT4048 panels side by side,
  separate controls, diagnostic metrics and sensor logs. Camera: display gamma /
  auto-stretch, the driver's exposure, gain and frame rate, and "Hold the exposure"
  (`camera_hold_exposure()`). ToF display starts **rotated 90°** to match PCB mounting
  (display only, not camera/ToF calibration). Farthest selection means the
  farthest valid *returned* target, not necessarily every object in the zone.

The MLX90640 is not implemented yet.

## PicoB bring-up (`picoB_bringup`) — tilt → motor test, working on the PCB

- **Hardware:** all four wheels — GA46-N20E-0043 N20 gearmotors (298:1,
  50 RPM at 6 V) with Hall encoders (see "Motors" below), 20 kHz PWM, front on channel A and rear on channel B of each driver.
  Left wheels: J10, driver pins PWMA GP22, PWMB GP28, direction GP27/GP26. Right
  wheels: J9, PWMA GP15, PWMB GP11, direction GP13/GP12. GP14 is STBY for both.
  AIN1+BIN1 / AIN2+BIN2 are tied on the PCB, so both motors on a side share
  direction: if a rear motor spins opposite its front one, swap its wires. If a
  whole side runs backwards, flip `LEFT_FORWARD` / `RIGHT_FORWARD` in
  `picoB/drivers/motor.c` (left is −1, right +1: both sides ran forward with these). All four
  wheels have encoders: J6 pins 1–8 are the right wheels (front 1–4 on GP9/GP8,
  rear 5–8 on GP7/GP6), pins 9–16 the left wheels (front 9–12 on GP5/GP4, rear
  13–16 on GP3/GP2).
  Adafruit #4502 ISM330DHCX breakout on SPI0 (GP16–19, mode 3, 1 MHz). The motors
  need battery power on J11; USB only powers the logic.
- **Differences from the PCB / PCB review:** the left/right labels are swapped on
  the motor and encoder connectors. The left motors are on **J10 (MOT_DRV_R, MR_\*
  nets)** and the right motors on **J9 (MOT_DRV_L, ML_\*)**. The encoders follow
  the motors: left-front on **J6 9–12 (ENC_RF_\*)**, left-rear on **J6 13–16
  (ENC_RB_\*)**, right-front on **J6 1–4 (ENC_LF_\*)**, right-rear on **J6 5–8
  (ENC_LB_\*)**. The firmware follows the actual wiring, not the net names.
- **Motors:** **GA46-N20E-0043**: N20 gearmotor, 298:1 (medium power), 50 RPM at
  6 V, stall 0.6 A (the TB6612FNG gives 1.2 A per channel, so fine), with a Hall
  encoder board (green power LED, powered from 3V3_B on J6). Encoder: **7 pulses
  per channel per motor turn = 28 counts** on every edge, × 298 = **8344 counts
  per wheel turn**; ~55 rpm on all four wheels at full power, lifted (≈ 0.26 m/s).
  All four encoder signs checked (+ = forward). After a motor or encoder change,
  check with `picoB_bringup` (below) before the robot firmware: its wheel stop
  would otherwise switch the motors off within 1 s.
- **IMU:** WHO_AM_I check, 416 Hz, ±2 g / ±250 dps (register values from the ST
  datasheet), gyro bias averaged at power-up. Tilt about X and Y comes from a
  complementary filter (gyro short-term, gravity long-term, 0.5 s time constant),
  so pushes along an axis barely register as tilt.
- **Control:** tilt about the breakout's X axis picks a side, always driving forward.
  The accelerometer reads +1 g along whichever axis points up, so tilt X is positive
  with the breakout's +Y end raised: **+Y up → right wheels, +Y down → left wheels**;
  the other side coasts. ±15° dead zone, then power ramps linearly to 100 % at ±90°.
- **Encoders:** all four wheels, quadrature counted by PIO (`drivers/quadrature.pio`,
  one state machine of `pio0` per wheel, every edge of both channels; internal
  pull-ups on), reported as output-shaft revolutions and RPM (28 × 298 = 8344
  counts/rev); ~55 RPM at full tilt.
- **Serial (USB):** nothing is printed and the driver stays in standby until a
  serial monitor is open; closing it stops the motor. Send `g` to enable, `s` to
  stop, `z` to zero revolutions. `1` `2` `3` `4` run LF, LR, RF, RR alone (up to full power in 3 s,
  held for 5 s even if the wheel stands still), `r` reverses the next ones. 10 Hz lines (units in the header): tilt X/Y (deg),
  acceleration ax/ay/az (g), gyro gx/gy/gz (deg/s), left/right power, then revolutions/rpm per
  wheel: LF, LR, RF, RR (left/right, front/rear; + = forward), RUN/STOP.

Keep the robot still for ~1 s after power-up (gyro bias).

**Encoder direction check** (after any motor or encoder change), robot lifted so
the wheels turn freely: flash `picoB_bringup`, open a serial monitor, press `g`.
Tilt the +Y end of the IMU breakout up: the right wheels drive forward and **RF and
RR rpm must be positive**. Tilt it down: the left wheels, **LF and LR positive**. A
wheel that turns backwards is a motor wire (swap it; a whole side backwards:
`LEFT_FORWARD` / `RIGHT_FORWARD` in `motor.c`). A wheel that turns forward with
negative rpm: flip its `direction` in `picoB/drivers/encoder.c`. An rpm stuck at 0
while the wheel turns: encoder wiring or power. Paste a few lines of each side.

## The bring-up viewer (PicoA)

Flash `picoA_bringup.uf2` first. PicoB's bring-up only needs a serial monitor.

1. With Node.js 24+, run `npm ci`, then `npm start` in `pc/bringup/`.
   With multiple Picos attached, use `npm start -- /dev/tty.usbmodem1101` (replace with PicoA's port;
   list candidates with `ls /dev/tty.usbmodem*`).
2. Open **http://127.0.0.1:8081/**. Restart the Node app after reflashing/reconnecting.
   Sensor initialization and errors appear in the page log.

In `picoA/`: `drivers/camera.c` (camera driver: continuous capture into three
buffers, one interrupt per frame, its own exposure control, row times) with
`drivers/hm0360_init.h` / `hm0360_regs.h` / `hm0360.pio`, and `bringup/camera.c`
(the bring-up main loop and serial commands); `drivers/vl53.c` / `drivers/lib/vl53l8cx/`: ST ULD integration
(`bringup/tof_stream.c`: the viewer's ToF packets and commands);
`drivers/opt4048.c`: OPT4048 polling and raw telemetry (conversion to lux/XYZ is in
`pc/bringup/src/opt4048.ts`).
In `picoB/`: `bringup/main.c` (tilt filter, control, serial), `drivers/imu.c`,
`drivers/motor.c`, `drivers/encoder.c` with `drivers/quadrature.pio`.
`pc/bringup/`: USB parsing (`src/protocol.ts`), server (`src/main.ts`) and viewer
(`public/`). Run `npm test` in `pc/bringup/` for software checks;
hardware behavior still needs PCB testing after changes.
