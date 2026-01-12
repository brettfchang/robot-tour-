#!/usr/bin/env python3
"""
Headless test of robot simulator - just runs the simulation and prints results
"""

import sys
# Use non-interactive backend
import matplotlib
matplotlib.use('Agg')

from robot_simulator import *

if __name__ == "__main__":
    print("=== Robot Tour Curve Simulator (Headless) ===")
    print(f"Move sequence: {MOVE_SEQUENCE}")
    print(f"Target time: {TARGET_RUN_TIME_SEC}s\n")

    # Generate path
    segments, total_length = generate_smooth_path(MOVE_SEQUENCE)
    print(f"Generated {len(segments)} path segments\n")

    # Create simulator
    sim = RobotSimulator(segments, total_length)
    sim.start_time = 0.0

    # Run simulation
    print("\n=== Running Simulation ===\n")
    running = True
    while running:
        running = sim.step(CONTROL_DT)

        # Print periodic updates
        if len(sim.history_time) % 100 == 0:
            elapsed = sim.current_time - sim.start_time
            dist_to_target = np.sqrt((sim.target_final_x - sim.state.x)**2 +
                                    (sim.target_final_y - sim.state.y)**2)
            print(f"t={elapsed:.2f}s Phase={sim.phase} Pos=({sim.state.x:.0f},{sim.state.y:.0f}) "
                  f"Hdg={sim.state.heading:.1f}° PWM=({sim.pwm_a},{sim.pwm_b}) Err={dist_to_target:.1f}mm")

    print("\nSimulation complete!")
