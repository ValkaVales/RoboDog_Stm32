# RoboDog_Stm32

Firmware for my home-built quadruped robot dog: the STM32H743 that runs its control loop and talks to all twelve leg drives.

## Videos

| Walking | Walking |
|---|---|
| [![The robot walking](https://img.youtube.com/vi/NN0olZ12tKU/hqdefault.jpg)](https://www.youtube.com/watch?v=NN0olZ12tKU) | [![The robot walking](https://img.youtube.com/vi/jNnypOkw2S4/hqdefault.jpg)](https://www.youtube.com/watch?v=jNnypOkw2S4) |

One leg jumping on the test rig: [first video](https://www.youtube.com/shorts/hHRWWYpjk2Y), [second video](https://www.youtube.com/shorts/6y9tGNvesp4).

In simulation: [walking](https://www.youtube.com/watch?v=04PafrVuNVA) in [RoboDog_Sim](https://github.com/ValkaVales/RoboDog_Sim), [PPO training](https://www.youtube.com/watch?v=YWU7nsmcQC0) in [TestRobotPPO](https://github.com/ValkaVales/TestRobotPPO).

## The robot

- About 22 kg, three actuated joints per leg: abduction, hip and knee.
- Hip and knee: GIM6010-8 actuators (8:1 gearbox, ODrive-based drives on CAN). The knee motor sits coaxially with the hip motor and drives the shin through a belt.
- Abduction: Eaglepower LA8308 KV90 motors with my own 3D-printed 9:1 planetary reducers, driven by two ODESC 3.6 dual-axis boards (ODrive-based).
- Two CAN buses: front legs on FDCAN1, rear legs on FDCAN2.
- Controller: STM32H743VIT6 at 480 MHz.
- Operator panel: a 320×240 ST7789 display and three buttons (Left, Right, OK).
- Power: a 10-cell LiFePO4 pack with a BMS.
- Frame of aluminium tubes with 3D-printed connectors and plates; legs printed in PETG.

## What the firmware does

- A 500 Hz control loop: leg inverse kinematics, a phase-based gait generator, and position targets for all 12 drives over CAN.
- Modes chosen from the on-screen menu: Hold, Straight Legs, Slow Squat, the gaits March Safe, Walk Safe, Walk Max and Walk Fast, and Lie Down.
- Calibrations: joint zeros on a stand (every joint is swept around its zero with and without a weight on each foot, and the corrected offsets are printed), and leg lengths on the floor.
- Compensation for the sag of the legs under load (a hip-knee stiffness per leg).
- Safety:
  - emergency stop: any two buttons together lower the body and release the drives;
  - battery guard: at low voltage the robot only holds, at critical voltage it lies down;
  - motor load guard: a running RMS torque of every drive against its continuous rating;
  - a fault on stale drive feedback, a soft landing after a fault, CAN bus-off recovery.
- A start-up screen with the state of every drive, errors on the screen, and detailed telemetry over UART (460800 baud, DMA) for offline analysis.
- Bench tests: one drive on its own, joint sweeps, CAN diagnostics.

## Code layout

| Path | Contents |
|---|---|
| `Core/CppCode/App/` | the composition root and the control loop; `app_config.h` holds every switch, `robot_wiring.cpp` the CAN ids, zero offsets, directions and torque constants of this particular robot |
| `Core/CppCode/RobotDog/` | the robot controller: kinematics, gaits, calibrations, squat, jump, terrain estimate. It is platform-independent: the same code also runs in my PC simulator [RoboDog_Sim](https://github.com/ValkaVales/RoboDog_Sim), and `dog_platform.h` switches between `DOG_PLATFORM_STM32` and `DOG_PLATFORM_PC` |
| `Core/CppCode/RobotDog/platform/` | the STM32 side of a leg: one ODESC abduction axis and two GIM6010 drives on CAN |
| `Core/CppCode/UI/`, `Core/CppCode/App/OperatorUI/` | the screens and the buttons |
| `Core/CppCode/TestMotors/` | bench tests |
| `Core/Src/`, `Core/Inc/`, `H743_RoboDog.ioc` | STM32CubeMX setup: clocks, FDCAN, SPI, UART, DMA |
| `Drivers/` | ST HAL and CMSIS |

The drivers for the motors (including the decoding of what the drives send back), the display and the CAN bus, the logging and the math come from my library [Stm32_MyLib](https://github.com/ValkaVales/Stm32_MyLib).

## Building

You need STM32CubeIDE and [Stm32_MyLib](https://github.com/ValkaVales/Stm32_MyLib) checked out next to this project, in a folder named `MyLib`:

```
git clone https://github.com/ValkaVales/Stm32_MyLib.git MyLib
git clone https://github.com/ValkaVales/RoboDog_Stm32.git H743_RoboDog
```

Then import both projects into the workspace (File → Import → General → Existing Projects into Workspace) and build `H743_RoboDog`. The library is linked into the project as the folder `PARENT-1-PROJECT_LOC/MyLib` and configured by `Core/Inc/proj_config.h`.

Regenerating code from the `.ioc` file needs the STM32Cube FW_H7 V1.12.1 package.

## Before you power it

This firmware drives strong motors and is tuned for one specific robot. The values in `robot_wiring.cpp` (CAN ids, zero offsets, directions, torque constants) belong to my robot; on other hardware they have to be found again, and the zero calibration helps with that. The robot is started hanging on a stand with the legs down, because the abduction encoders need an index search at power-up.

## Status

Work in progress and changing often. The robot stands, squats and walks with slow, statically stable gaits.

## License

My code is licensed under the Apache License, Version 2.0 — see [LICENSE](LICENSE) and [NOTICE](NOTICE). Copyright 2025-2026 Oleksii Kharkov. `Drivers/` keeps ST's license terms: BSD-3-Clause for the HAL and Apache-2.0 for CMSIS, as stated in the `LICENSE.txt` files there.
