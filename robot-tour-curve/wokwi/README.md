# Wokwi Simulation for Robot Tour Curve

## How to Use

### Option 1: Wokwi VS Code Extension (Recommended)
1. Install the [Wokwi VS Code extension](https://marketplace.visualstudio.com/items?itemName=wokwi.wokwi-vscode)
2. Open this folder in VS Code
3. Press F1 and select "Wokwi: Start Simulator"

### Option 2: Wokwi Web (Manual Setup)
1. Go to https://wokwi.com/
2. Create a new Arduino Uno project
3. Copy the contents of `sketch.ino` into the editor
4. Copy the contents of `diagram.json` into the diagram.json tab
5. Click "Start Simulation"

## What's Simulated

- ✅ Arduino Uno
- ✅ MPU6050 Gyroscope (mocked - uses simulated heading)
- ✅ Button on pin 8
- ✅ **Motors - SOFTWARE MOCKED (PWM → encoder counts)**
- ✅ **Encoders - SOFTWARE MOCKED (realistic counts based on motor PWM)**
- ✅ Robot physics (position, heading, differential drive)

## Software Mocks

The code includes software mocks enabled by `#define WOKWI_SIM`:

### Motor/Encoder Simulation
- Converts motor PWM values to realistic wheel RPMs
- Simulates encoder count changes based on wheel speeds
- Models differential drive kinematics (position and heading)
- Updates at high frequency in the main loop

### Simulated Parameters
- PWM 100 → ~50 RPM
- PWM 180 → ~90 RPM
- Realistic acceleration/deceleration based on control loop timing
- Accurate encoder counts matching COUNTS_PER_REV and WHEEL_DIAMETER_MM

### What You'll See
- Realistic position updates in Serial output
- Path following behavior through all 3 phases
- Turn-in-place simulation
- Final approach and completion

## Running the Simulation

1. Open Serial Monitor (115200 baud)
2. Click the green button to start
3. Watch the robot execute the path in the Serial output
4. You'll see:
   - Phase 1: Curve following with lookahead control
   - Phase 2: Turn to face target position
   - Phase 3: Drive straight to endpoint
   - Final statistics (time, position, heading)

## Disabling Simulation

To use on real hardware, comment out line 7 in `sketch.ino`:
```cpp
// #define WOKWI_SIM
```

This will restore hardware encoder ISR and real gyro reading.
