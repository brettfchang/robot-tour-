# Robot Tour Curve Python Simulator

A complete Python simulation of the Arduino robot path following algorithm with real-time visualization.

## Features

- ✅ **Complete path generation** - Parses move sequences, generates smooth curves with arcs
- ✅ **3-phase control** - Curve following, turn to target, drive to target
- ✅ **Realistic physics** - Differential drive kinematics, motor PWM simulation
- ✅ **Real-time visualization** - Animated robot following the path
- ✅ **PID controllers** - Same gains as Arduino code
- ✅ **Performance metrics** - Error plots, timing analysis

## Installation

```bash
cd simulator
pip install -r requirements.txt
```

## Usage

```bash
python robot_simulator.py
```

This will:
1. Generate the path from the move sequence
2. Run the simulation with the 3-phase control algorithm
3. Display an animated visualization showing:
   - Robot position and heading (orange circle with red arrow)
   - Planned path (blue line/arcs)
   - Actual trail (green line)
   - Real-time stats (time, phase, position, PWM, error)
   - Error plot over time

## Configuration

Edit the constants at the top of `robot_simulator.py`:

```python
MOVE_SEQUENCE = "2R2"           # Move sequence to execute
TARGET_RUN_TIME_SEC = 5.5       # Desired completion time
LOOKAHEAD_TIME_SEC = 0.3        # Lookahead distance parameter
```

All robot parameters (wheel diameter, PID gains, etc.) match the Arduino code.

## What You'll See

### Left Panel: Robot Animation
- **Blue path** - The planned smooth path
- **Green dot** - Start position
- **Red dot** - Target position
- **Orange circle** - Robot body
- **Red arrow** - Robot heading direction
- **Green trail** - Actual path taken
- **Info box** - Real-time stats

### Right Panel: Error Plot
- Shows distance to target over time
- Helps visualize convergence and performance

## Testing Different Sequences

Modify `MOVE_SEQUENCE` to test different paths:
- `"2R2R2R2R"` - Square pattern
- `"3R3L3R3L"` - Zigzag
- `"4"` - Straight line
- `"2R2"` - L-shape

## Tuning PID Gains

Adjust PID constants to see how they affect performance:

```python
# Speed control
SPEED_KP = 0.4
SPEED_KI = 0.05
SPEED_KD = 0.1

# Steering control
STEER_KP = 2.5
STEER_KI = 0.1
STEER_KD = 0.2
```

Watch the animation to see if the robot:
- Oscillates (reduce KP or increase KD)
- Overshoots (reduce KP or KI)
- Responds slowly (increase KP)
- Has steady-state error (increase KI)

## Output

The simulator prints:
1. Path generation summary
2. Phase parameters (distances, speeds, times)
3. Phase transition messages
4. Final completion statistics

Example:
```
=== Robot Tour Curve Simulator ===
Move sequence: 2R2
Target time: 5.5s

Path length: 1119.7mm
Phase 1: 1058.4mm in 4.0s @ 264.6mm/s
Phase 2: Turn to target position
Phase 3: Approach 61.3mm
Target: (500, 500) @ 90°

Phase 1 complete at t=4.01s
Phase 2 complete at t=4.32s

==== PATH COMPLETE ====
Total time: 5.12s (target: 5.5s)
Final pos: (502.3, 498.7) @ 89.8°
Error: 2.9mm
```

## Comparison with Real Robot

The simulator uses the exact same control logic as the Arduino code, so you can:
- Test new move sequences before deploying
- Tune PID gains in simulation
- Verify timing and phase transitions
- Debug control issues without hardware

## Differences from Real Hardware

The simulator assumes:
- Perfect motor response (no friction, slip, or saturation)
- Perfect sensors (no encoder noise or gyro drift)
- Instantaneous PWM changes

Real hardware will have:
- Motor saturation and dead zones
- Wheel slip on turns
- Sensor noise and drift
- Battery voltage variations

Use the simulator for algorithm development, then fine-tune on real hardware.
