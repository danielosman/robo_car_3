# Measured on the robot

Numbers measured on the robot or computed from the build. The sensors' data sheets next to
ours: [CAMERA_PARAMS.md](CAMERA_PARAMS.md), [TOF_PARAMS.md](TOF_PARAMS.md).

## On waxed wood

| | Value |
|---|---|
| Odometry after a 50 cm square | within ~1 cm and ~1° of the real end pose (the test overshoots each turn 0.5-1.8°, so it ends at ~363°) |
| Encoder distance | +0.15 % over 2 m: `WHEEL_DIAMETER_M` 9.0 cm, no correction |
| Gyro bias | ~−0.33 °/s, wandering < 0.01 °/s over 10 min; re-measured whenever still |
| Gyro scale | 0.42 % low (~1.5° per full turn; 11 Oct, a 360° test); about 1.3 % low on the 15 Nov drives. No correction on the robot; the PC's pose check learns it |
| Effective track width | 28.6 cm (geometric 22.5 cm: the wheels skid) |
| Turning in place | the body slides ~1.5 cm per turn, which odometry can't see; roll −3…−5° |
| Floor rows 6 / 7 / 8 | before the lift (ToF at 7 cm): see the floor at ~47 / 31 / 21 cm along the ray; rows 7-8 steady to ±1-2 cm. At 9 cm computed ~61 / 37 / 27, not measured yet |
| Camera (living room, evening light) | line period 42.7 µs (~12 MHz pixel clock, 512 per line); exposure 40 ms × gain 5.9 for mean brightness ~98, so 24.9 frames/s; a still scene's blocks repeat within ±1 between frames (no flicker bands) |
| VL53 unsure readings | before the lift (ToF at 7 cm): most zones above the floor rows report a faint unsure target at ~30 cm (signal 3-10 kcps/SPAD), the distance where rows 7-8 see the floor (150-730): the floor's echo inside the sensor; the real target is the next one, sure. Use only sure targets (status 5, 6, 9) |
| VL53 on the waxed floor | the 6th row sometimes reads a reflection (e.g. the wall); rows 7-8 can read "beyond the floor" in front of glossy furniture (`?`); status 12 zones (two surfaces in one zone) come and go with the scene |

## Memory and stack (computed from the build, PicoA)

| | Value |
|---|---|
| RAM | ~87 KB free of 512 (computed from the build after step 6; `status` prints it): the snapshot buffer 22 KB, vision ~30 KB, the bulk lane 40 KB, the control lane 16 KB, lwIP's send buffer; no whole-house map on the robot (the PC's); everything static, no `malloc` linked |
| Core-0 stack | ~6.4 KB worst case: main loop 4.8 KB (`watch_tof_add()` 4.3 KB, its blobs included), lwIP interrupt 0.75-1.3 KB, USB 0.25 KB. The SDK's 2 KB is nominal; the stack has 8 KB (both scratch banks) while core 1 is unused |

`tools/stack_depth.py` recomputes the stack (how to build for it: the script's
header). Re-run it after adding big locals and before core 1 is started.
