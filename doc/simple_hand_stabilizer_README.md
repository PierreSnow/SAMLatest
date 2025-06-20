# Simple Hand Stabilizer Controller

An extremely simple hand stabilization control script for the SAM system that uses the BNO055 IMU's Euler angles to keep the hand's orientation fixed in the world.

## Overview

This controller uses a direct proportional control law with BNO055 Euler angles:

- **P_pronosup × (encoder_pronosup - bno_roll)** → Wrist Pronation forward/backward command
- **P_flex × (encoder_flex - bno_yaw)** → Wrist Flexion forward/backward command

## Features

- **Extremely Simple**: Only basic P control with forward/backward commands
- **Direct Control**: Uses encoder positions directly compared to BNO055 angles
- **Live Monitoring**: Prints Euler angles to terminal when running
- **Easy Tuning**: Simple menu items to set P gains
- **Start/Stop Control**: Easy menu commands to start and stop the control loop

## Menu Commands

| Command | Description | Usage |
|---------|-------------|-------|
| `pprono` | Set P gain for pronation/supination | `pprono 2.0` or `pprono` (to see current) |
| `pflex` | Set P gain for flexion/extension | `pflex 1.5` or `pflex` (to see current) |
| `start` | Start the control loop | `start` |
| `stop` | Stop the control loop | `stop` |

## How It Works

1. **Read IMU**: Continuously reads Euler angles from BNO055 (roll, pitch, yaw)
2. **Read Encoders**: Gets current joint positions from encoders  
3. **Apply P Control**: Direct proportional control law:
   - `pronosup_command = P_pronosup * (encoder_pronosup - bno_roll)`
   - `flex_command = P_flex * (encoder_flex - bno_yaw)`
4. **Send Commands**: Sends forward/backward commands directly to joints
5. **Print Angles**: Displays BNO Euler angles every 0.5 seconds

## Usage

1. Access the hand stabilizer menu:
   ```
   handstab
   ```

2. Set proportional gains (start with low values):
   ```
   pprono 1.0
   pflex 1.0
   ```

3. Start the control loop:
   ```
   start
   ```

4. Monitor the printed Euler angles and adjust gains as needed:
   ```
   pprono 2.0
   pflex 1.5
   ```

5. Stop when done:
   ```
   stop
   ```

## Control Tuning

- **Start with low gains** (0.5-1.0) and increase gradually
- **Positive gains**: Normal operation
- **Higher gains**: More aggressive correction, but may cause oscillations
- **Watch the terminal output**: Euler angles help understand IMU orientation

## Safety

- Joints are automatically stopped when the controller is stopped or destroyed
- Exception handling prevents crashes from communication errors
- Simple design minimizes complexity and potential issues

## Technical Details

- **Loop Rate**: 20Hz (50ms period)
- **Control Law**: Direct P control without any filtering or limits
- **Angle Units**: Degrees throughout
- **Joint Commands**: Uses `forward()` method for direct command sending
