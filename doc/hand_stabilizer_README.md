# Hand Stabilizer Controller

A simple proportional controller that stabilizes the hand using Euler angles from the BNO055 IMU.

## Overview

This controller uses the roll and yaw angles from the BNO055 IMU to provide stability control for the prosthetic hand through wrist movements:

- **Roll angle** → Wrist Pronation/Supination velocity
- **Yaw angle** → Wrist Flexion/Extension velocity

## Features

- Simple P (Proportional) controller
- Real-time parameter tuning through menu interface
- Angle deadzone to prevent unwanted small movements
- Velocity limiting for safety
- Audio feedback for calibration and taring

## Usage

### 1. Access the Controller
From the main SAM menu, select `handstab` to enter the Hand Stabilizer submenu.

### 2. Initial Setup
1. **Calibrate joints**: Run `calib` to calibrate the wrist joints
2. **Tare BNO055**: Run `tare` to set the reference angles (hold hand in desired neutral position)

### 3. Start the Controller
Run `start` to begin the stabilization loop.

### 4. Tune Parameters
Use the `tune` submenu to adjust controller gains:
- `proll <value>`: Set P gain for roll → pronation/supination (default: 2.0)
- `pyaw <value>`: Set P gain for yaw → flexion/extension (default: 2.0)
- `show`: Display current parameter values

## How It Works

1. **Read IMU**: Continuously reads Euler angles from BNO055
2. **Calculate Errors**: Computes angle differences from reference (tared) positions
3. **Apply Deadzone**: Ignores small errors within ±2° deadzone
4. **P Control**: Multiplies errors by gains to get desired velocities
5. **Limit & Send**: Applies velocity limits (±50°/s) and sends to joints

## Control Mapping

```
Roll Error × P_gain_roll → Wrist Pronation/Supination Velocity
Yaw Error × P_gain_yaw → Wrist Flexion/Extension Velocity
```

## Safety Features

- Maximum velocity limit: ±50°/s
- Deadzone around reference: ±2°
- Exception handling for joint communication errors
- Automatic joint stopping on controller exit

## Tips

- Start with low gains (1-2) and increase gradually
- Retare the IMU if the neutral position changes
- Use the debug output to monitor performance
- Ensure joints are calibrated before use

## Future Enhancements

This basic P controller can be extended with:
- I (Integral) and D (Derivative) terms for PID control
- Adaptive gain scheduling
- Additional IMU filtering
- Integration with other sensors
