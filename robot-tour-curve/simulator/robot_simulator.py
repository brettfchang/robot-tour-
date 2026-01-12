#!/usr/bin/env python3
"""
Robot Tour Curve Simulator
Simulates the 3-phase path following algorithm with visualization
"""

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.patches import Circle, Rectangle, FancyArrow
from dataclasses import dataclass
from typing import List, Tuple
import time

# ==================== Configuration (matches Arduino code) ====================
# Move Sequence
MOVE_SEQUENCE = "2R2"
TARGET_RUN_TIME_SEC = 5.5
LOOKAHEAD_TIME_SEC = 0.3

# Move Distance Presets (mm)
FWD_SHORT = 250
FWD_MEDIUM = 500
FWD_LONG = 1000
FWD_XLONG = 1500
BWD_SHORT = 500
BWD_LONG = 1000
TURN_90 = 90
TURN_180 = 180

# Robot Geometry
COUNTS_PER_REV = 900.0
WHEEL_DIAMETER_MM = 73.02
WHEEL_BASE_MM = 172.3
DIR_A_SIGN = -1
DIR_B_SIGN = +1

# Path Generation
CORNER_ARC_RADIUS = 175.0
CORNER_TRANSITION_DISTANCE = 175.0

# Control Parameters
CONTROL_LOOP_HZ = 100.0
CONTROL_DT = 1.0 / CONTROL_LOOP_HZ

# PID Gains - Speed
SPEED_KP = 0.5  # Tuned for velocity-based control
SPEED_KI = 0.05
SPEED_KD = 0.0  # Disable D term to prevent oscillation

# PID Gains - Steering
STEER_KP = 2.5
STEER_KI = 0.1
STEER_KD = 0.2
STEER_OUT_MIN = -120.0
STEER_OUT_MAX = 120.0

# PWM Limits
MIN_PWM = 100
MAX_PWM = 180

# Path tolerance
PATH_REACHED_TOLERANCE = 30.0

# Derived constants
MM_PER_COUNT = (np.pi * WHEEL_DIAMETER_MM) / COUNTS_PER_REV


# ==================== Data Structures ====================
@dataclass
class PathSegment:
    seg_type: str  # 'LINE' or 'ARC'
    startX: float
    startY: float
    endX: float
    endY: float
    param1: float  # For ARC: centerX
    param2: float  # For ARC: centerY
    length: float
    heading1: float  # Start heading
    heading2: float  # End heading or sweep


@dataclass
class RobotState:
    x: float = 0.0
    y: float = 0.0
    heading: float = 0.0  # degrees


class PID:
    def __init__(self, kp, ki, kd, out_min, out_max):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.out_min = out_min
        self.out_max = out_max
        self.i = 0.0
        self.prev_err = 0.0

    def step(self, err, dt, debug=False):
        if dt < 0.0001:
            dt = 0.0001
        self.i += err * dt
        i_max = (0.5 * self.out_max / self.ki) if self.ki > 0 else 1000.0
        self.i = np.clip(self.i, -i_max, i_max)
        d = (err - self.prev_err) / dt
        self.prev_err = err
        output = self.kp * err + self.ki * self.i + self.kd * d
        return np.clip(output, self.out_min, self.out_max)

    def reset(self):
        self.i = 0.0
        self.prev_err = 0.0


# ==================== Path Generation ====================
def parse_move_sequence(sequence: str) -> List[Tuple[float, float, float]]:
    """Parse move sequence into waypoints (x, y, heading)"""
    waypoints = []
    x, y, heading = 0.0, 0.0, 0.0

    for c in sequence:
        distance = 0.0
        turn_angle = 0.0

        if c == '1':
            distance = FWD_SHORT
        elif c == '2':
            distance = FWD_MEDIUM
        elif c == '3':
            distance = FWD_LONG
        elif c == '4':
            distance = FWD_XLONG
        elif c == '5':
            distance = -BWD_SHORT
        elif c == '6':
            distance = -BWD_LONG
        elif c == 'R':
            turn_angle = TURN_90
        elif c == 'r':
            turn_angle = TURN_180
        elif c == 'L':
            turn_angle = -TURN_90
        elif c == 'l':
            turn_angle = -TURN_180
        else:
            continue

        if distance != 0:
            heading_rad = np.deg2rad(heading)
            new_x = x + distance * np.cos(heading_rad)
            new_y = y + distance * np.sin(heading_rad)
            waypoints.append((new_x, new_y, heading, False))
            x, y = new_x, new_y

        if turn_angle != 0:
            heading = (heading + turn_angle) % 360
            waypoints.append((x, y, heading, True))

    return waypoints


def generate_smooth_path(sequence: str) -> Tuple[List[PathSegment], float]:
    """Generate smooth path segments from move sequence"""
    waypoints = parse_move_sequence(sequence)
    print(f"Waypoints: {waypoints}")

    # Extract translation waypoints with exit headings
    trans_wps = []
    for i, (x, y, hdg, is_rot) in enumerate(waypoints):
        if not is_rot:
            exit_hdg = hdg
            # Find next rotation for exit heading
            for j in range(i + 1, len(waypoints)):
                if waypoints[j][3]:  # is_rotation
                    exit_hdg = waypoints[j][2]
                    break
            trans_wps.append((x, y, hdg, exit_hdg))

    segments = []
    total_length = 0.0

    # Track current position and heading as we build the path
    curr_x, curr_y = 0.0, 0.0
    curr_hdg = 0.0

    for i, (wp_x, wp_y, entry_hdg, exit_hdg) in enumerate(trans_wps):
        # Calculate arc start point (transition distance before waypoint)
        arc_start_x = wp_x - CORNER_TRANSITION_DISTANCE * np.cos(np.deg2rad(entry_hdg))
        arc_start_y = wp_y - CORNER_TRANSITION_DISTANCE * np.sin(np.deg2rad(entry_hdg))

        # Add line segment from current position to arc start
        if i > 0 or np.sqrt(arc_start_x**2 + arc_start_y**2) > 1.0:  # Skip tiny initial segments
            seg_len = np.sqrt((arc_start_x - curr_x)**2 + (arc_start_y - curr_y)**2)
            if seg_len > 1.0:  # Only add if meaningful length
                segments.append(PathSegment('LINE', curr_x, curr_y, arc_start_x, arc_start_y,
                                          0, 0, seg_len, curr_hdg, curr_hdg))
                total_length += seg_len

        # Update current position
        curr_x, curr_y = arc_start_x, arc_start_y
        curr_hdg = entry_hdg

        # Add arc if there's a heading change
        hdg_change = (exit_hdg - entry_hdg + 180) % 360 - 180
        if abs(hdg_change) > 5.0:
            # Calculate arc center (perpendicular to entry heading)
            perp_hdg = entry_hdg + (90 if hdg_change > 0 else -90)
            center_x = curr_x + CORNER_ARC_RADIUS * np.cos(np.deg2rad(perp_hdg))
            center_y = curr_y + CORNER_ARC_RADIUS * np.sin(np.deg2rad(perp_hdg))

            # Calculate arc endpoint (perpendicular from center at exit heading)
            # The endpoint is opposite the center relative to the exit direction
            # For left turn: center is at +90, endpoint is at -90 from exit heading
            # For right turn: center is at -90, endpoint is at +90 from exit heading
            exit_perp_hdg = exit_hdg - (90 if hdg_change > 0 else -90)
            arc_end_x = center_x + CORNER_ARC_RADIUS * np.cos(np.deg2rad(exit_perp_hdg))
            arc_end_y = center_y + CORNER_ARC_RADIUS * np.sin(np.deg2rad(exit_perp_hdg))

            arc_len = CORNER_ARC_RADIUS * abs(np.deg2rad(hdg_change))
            segments.append(PathSegment('ARC', curr_x, curr_y, arc_end_x, arc_end_y,
                                      center_x, center_y, arc_len, entry_hdg, hdg_change))
            total_length += arc_len

            # Update current position and heading
            curr_x, curr_y = arc_end_x, arc_end_y
            curr_hdg = exit_hdg

    # Debug: print segment info
    for i, seg in enumerate(segments):
        print(f"Segment {i}: {seg.seg_type} from ({seg.startX:.1f},{seg.startY:.1f}) to ({seg.endX:.1f},{seg.endY:.1f})")
        if seg.seg_type == 'ARC':
            # Verify arc geometry
            d_start = np.sqrt((seg.startX - seg.param1)**2 + (seg.startY - seg.param2)**2)
            d_end = np.sqrt((seg.endX - seg.param1)**2 + (seg.endY - seg.param2)**2)
            print(f"  Center: ({seg.param1:.1f},{seg.param2:.1f}), sweep: {seg.heading2:.1f}°")
            print(f"  Radius check: start={d_start:.1f}mm, end={d_end:.1f}mm (should both be {CORNER_ARC_RADIUS}mm)")

    return segments, total_length


def get_point_on_segment(seg: PathSegment, dist_along: float) -> Tuple[float, float, float]:
    """Get (x, y, heading) at a distance along a segment"""
    t = np.clip(dist_along / seg.length, 0.0, 1.0)

    if seg.seg_type == 'LINE':
        x = seg.startX + t * (seg.endX - seg.startX)
        y = seg.startY + t * (seg.endY - seg.startY)
        heading = seg.heading1
    else:  # ARC
        center_x = seg.param1
        center_y = seg.param2
        sweep = seg.heading2
        start_angle = np.deg2rad(seg.heading1 + (90 if sweep < 0 else -90))
        angle = start_angle + t * np.deg2rad(sweep)
        x = center_x + CORNER_ARC_RADIUS * np.cos(angle)
        y = center_y + CORNER_ARC_RADIUS * np.sin(angle)
        heading = (seg.heading1 + t * sweep) % 360

    return x, y, heading


def find_point_at_distance(segments: List[PathSegment], distance: float) -> Tuple[float, float, float]:
    """Find (x, y, heading) at a given distance along the path"""
    accumulated = 0.0
    for seg in segments:
        if accumulated + seg.length >= distance:
            dist_into_seg = distance - accumulated
            return get_point_on_segment(seg, dist_into_seg)
        accumulated += seg.length

    # Past end, return last point
    if segments:
        return segments[-1].endX, segments[-1].endY, segments[-1].heading1 + (segments[-1].heading2 if segments[-1].seg_type == 'ARC' else 0)
    return 0, 0, 0


# ==================== Robot Simulator ====================
class RobotSimulator:
    def __init__(self, segments: List[PathSegment], total_path_length: float):
        self.segments = segments
        self.total_path_length = total_path_length

        # Calculate phase parameters
        self.final_approach_distance = LOOKAHEAD_TIME_SEC * (total_path_length / TARGET_RUN_TIME_SEC)
        self.curve_phase_distance = total_path_length - self.final_approach_distance
        self.curve_phase_time = TARGET_RUN_TIME_SEC - 1.5
        self.target_speed = self.curve_phase_distance / self.curve_phase_time

        # Get final target
        self.target_final_x = segments[-1].endX
        self.target_final_y = segments[-1].endY
        self.target_final_heading = segments[-1].heading1 + (segments[-1].heading2 if segments[-1].seg_type == 'ARC' else 0)

        print(f"Path length: {total_path_length:.1f}mm")
        print(f"Phase 1: {self.curve_phase_distance:.1f}mm in {self.curve_phase_time:.1f}s @ {self.target_speed:.1f}mm/s")
        print(f"Phase 2: Turn to target position")
        print(f"Phase 3: Approach {self.final_approach_distance:.1f}mm")
        print(f"Target: ({self.target_final_x:.0f}, {self.target_final_y:.0f}) @ {self.target_final_heading:.0f}°")

        # Robot state
        self.state = RobotState()
        self.phase = 'CURVE_FOLLOWING'
        self.start_time = 0.0
        self.current_time = 0.0

        # PIDs
        self.pid_speed = PID(SPEED_KP, SPEED_KI, SPEED_KD, -255, 255)
        self.pid_steer = PID(STEER_KP, STEER_KI, STEER_KD, STEER_OUT_MIN, STEER_OUT_MAX)

        # Motor state
        self.pwm_a = 0
        self.pwm_b = 0

        # Distance tracking
        self.traveled_distance = 0.0
        self.prev_x = 0.0
        self.prev_y = 0.0

        # History for plotting
        self.history_x = []
        self.history_y = []
        self.history_heading = []
        self.history_time = []

    def apply_pwm_floor(self, pwm):
        if pwm > 0 and pwm < MIN_PWM:
            return MIN_PWM
        if pwm < 0 and -pwm < MIN_PWM:
            return -MIN_PWM
        return pwm

    def normalize_angle(self, angle):
        """Normalize angle to [0, 360)"""
        return angle % 360

    def angle_diff(self, target, current):
        """Calculate shortest angle difference"""
        diff = target - current
        while diff > 180:
            diff -= 360
        while diff < -180:
            diff += 360
        return diff

    def pwm_to_velocity(self, pwm):
        """Convert PWM to wheel velocity in mm/s"""
        if abs(pwm) < MIN_PWM:
            return 0.0
        sign = 1.0 if pwm >= 0 else -1.0
        abs_pwm = abs(pwm)
        # Linear model: 100->50rpm, 180->90rpm
        rpm = 0.5 * (abs_pwm - MIN_PWM) + 50
        velocity = sign * rpm * (np.pi * WHEEL_DIAMETER_MM) / 60.0
        return velocity

    def get_robot_velocity(self):
        """Get current forward velocity of robot in mm/s"""
        vel_left = self.pwm_to_velocity(self.pwm_a)
        vel_right = self.pwm_to_velocity(self.pwm_b)
        return 0.5 * (vel_left + vel_right)

    def update_physics(self, dt):
        """Update robot physics based on motor PWM"""
        # Convert PWM directly to wheel velocities (mm/s)
        # Motor A = left wheel, Motor B = right wheel
        vel_left = self.pwm_to_velocity(self.pwm_a)
        vel_right = self.pwm_to_velocity(self.pwm_b)

        # Standard differential drive kinematics
        avg_vel = 0.5 * (vel_left + vel_right)
        angular_vel = (vel_right - vel_left) / WHEEL_BASE_MM  # rad/s

        # Update pose
        heading_rad = np.deg2rad(self.state.heading)
        self.state.x += avg_vel * np.cos(heading_rad) * dt
        self.state.y += avg_vel * np.sin(heading_rad) * dt
        self.state.heading += np.rad2deg(angular_vel * dt)
        self.state.heading = self.normalize_angle(self.state.heading)

    def step(self, dt):
        """Run one control step"""
        self.current_time += dt
        elapsed = self.current_time - self.start_time

        # Phase-specific control (calculate motor commands first)
        if self.phase == 'CURVE_FOLLOWING':
            self.curve_following_control(elapsed, dt)
        elif self.phase == 'TURN_TO_TARGET':
            self.turn_to_target_control(dt)
        elif self.phase == 'DRIVE_TO_TARGET':
            self.drive_to_target_control(dt)

        # Update physics based on motor commands
        self.update_physics(dt)

        # Track distance traveled
        dx = self.state.x - self.prev_x
        dy = self.state.y - self.prev_y
        self.traveled_distance += np.sqrt(dx**2 + dy**2)
        self.prev_x = self.state.x
        self.prev_y = self.state.y

        # Record history
        self.history_x.append(self.state.x)
        self.history_y.append(self.state.y)
        self.history_heading.append(self.state.heading)
        self.history_time.append(self.current_time)

        return self.phase != 'DONE'

    def curve_following_control(self, elapsed, dt):
        target_distance = elapsed * self.target_speed

        # Phase 1 ends when we've traveled the planned curve distance along the timeline
        if target_distance >= self.curve_phase_distance:
            self.pwm_a = 0
            self.pwm_b = 0
            self.phase = 'TURN_TO_TARGET'
            self.pid_steer.reset()
            print(f"Phase 1 complete at t={elapsed:.2f}s")
            return

        lookahead_distance = min(target_distance + LOOKAHEAD_TIME_SEC * self.target_speed, self.curve_phase_distance)

        target_x, target_y, target_heading = find_point_at_distance(self.segments, lookahead_distance)

        dx = target_x - self.state.x
        dy = target_y - self.state.y
        dist_to_target = np.sqrt(dx**2 + dy**2)

        # Pure pursuit: steer toward the lookahead point, not the heading at that point
        angle_to_lookahead = np.rad2deg(np.arctan2(dy, dx))
        heading_error = self.angle_diff(angle_to_lookahead, self.state.heading)

        # Speed control - simple feedforward (direct PWM calculation from target speed)
        # Linear motor model: 100 PWM = 50 RPM, 180 PWM = 90 RPM
        # velocity (mm/s) = RPM * pi * wheel_diameter / 60
        # Invert: RPM = velocity * 60 / (pi * wheel_diameter)
        # PWM = (RPM - 50) / 0.5 + 100
        if self.target_speed > 1.0:
            target_rpm = self.target_speed * 60.0 / (np.pi * WHEEL_DIAMETER_MM)
            base_pwm = int((target_rpm - 50.0) / 0.5 + MIN_PWM)
            base_pwm = int(np.clip(base_pwm, MIN_PWM, MAX_PWM))
        else:
            base_pwm = 0

        # Steering control
        steer_cmd = self.pid_steer.step(heading_error, dt)
        turn_pwm = int(np.clip(steer_cmd, STEER_OUT_MIN, STEER_OUT_MAX))

        # CRITICAL FIX: Limit steering so neither wheel drops below MIN_PWM
        # This prevents one wheel from stopping during curve following
        max_turn = base_pwm - MIN_PWM  # Maximum turn that keeps slower wheel at MIN_PWM
        if max_turn > 0:
            turn_pwm = np.clip(turn_pwm, -max_turn, max_turn)

        self.pwm_a = np.clip(base_pwm - turn_pwm, -MAX_PWM, MAX_PWM)
        self.pwm_b = np.clip(base_pwm + turn_pwm, -MAX_PWM, MAX_PWM)

    def turn_to_target_control(self, dt):
        dx = self.target_final_x - self.state.x
        dy = self.target_final_y - self.state.y
        angle_to_target = np.rad2deg(np.arctan2(dy, dx))

        heading_error = self.angle_diff(angle_to_target, self.state.heading)

        if abs(heading_error) < 2.0:
            self.pwm_a = 0
            self.pwm_b = 0
            self.phase = 'DRIVE_TO_TARGET'
            self.pid_speed.reset()
            self.pid_steer.reset()
            print(f"Phase 2 complete at t={self.current_time - self.start_time:.2f}s")
            return

        steer_cmd = self.pid_steer.step(heading_error, dt)
        turn_pwm = int(np.clip(steer_cmd, -MAX_PWM, MAX_PWM))
        turn_pwm = self.apply_pwm_floor(turn_pwm)

        self.pwm_a = -turn_pwm
        self.pwm_b = turn_pwm

    def drive_to_target_control(self, dt):
        dx = self.target_final_x - self.state.x
        dy = self.target_final_y - self.state.y
        dist_to_target = np.sqrt(dx**2 + dy**2)

        # Steer towards the target position (not final heading!)
        angle_to_target = np.rad2deg(np.arctan2(dy, dx))
        heading_error = self.angle_diff(angle_to_target, self.state.heading)

        if dist_to_target < PATH_REACHED_TOLERANCE:
            self.pwm_a = 0
            self.pwm_b = 0
            self.phase = 'DONE'
            total_time = self.current_time - self.start_time
            print(f"\n==== PATH COMPLETE ====")
            print(f"Total time: {total_time:.2f}s (target: {TARGET_RUN_TIME_SEC:.1f}s)")
            print(f"Final pos: ({self.state.x:.1f}, {self.state.y:.1f}) @ {self.state.heading:.1f}°")
            print(f"Error: {dist_to_target:.1f}mm")
            return

        # Simple proportional speed control based on distance
        # Speed decreases as we approach target
        if dist_to_target < 20:
            desired_speed = dist_to_target * 5.0  # Slow down close to target
        else:
            desired_speed = min(200.0, dist_to_target * 2.0)

        # Convert to base PWM
        base_pwm = int(MIN_PWM + (desired_speed / 191.0) * (MAX_PWM - MIN_PWM))
        base_pwm = np.clip(base_pwm, MIN_PWM, MAX_PWM)

        steer_cmd = self.pid_steer.step(heading_error, dt)
        turn_pwm = int(np.clip(steer_cmd, STEER_OUT_MIN, STEER_OUT_MAX))

        self.pwm_a = np.clip(base_pwm - turn_pwm, -MAX_PWM, MAX_PWM)
        self.pwm_b = np.clip(base_pwm + turn_pwm, -MAX_PWM, MAX_PWM)


# ==================== Visualization ====================
def plot_path_segments(ax, segments):
    """Plot the path segments"""
    for seg in segments:
        if seg.seg_type == 'LINE':
            ax.plot([seg.startX, seg.endX], [seg.startY, seg.endY], 'b-', linewidth=2, alpha=0.5)
        else:  # ARC
            center_x, center_y = seg.param1, seg.param2
            start_angle = np.deg2rad(seg.heading1 + (90 if seg.heading2 < 0 else -90))
            sweep = seg.heading2
            angles = np.linspace(start_angle, start_angle + np.deg2rad(sweep), 50)
            xs = center_x + CORNER_ARC_RADIUS * np.cos(angles)
            ys = center_y + CORNER_ARC_RADIUS * np.sin(angles)
            ax.plot(xs, ys, 'b-', linewidth=2, alpha=0.5)


def animate_robot(segments, total_length):
    """Animate the robot following the path"""
    sim = RobotSimulator(segments, total_length)
    sim.start_time = 0.0

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6))

    # Path plot
    plot_path_segments(ax1, segments)
    ax1.plot(0, 0, 'go', markersize=10, label='Start')
    ax1.plot(sim.target_final_x, sim.target_final_y, 'ro', markersize=10, label='Target')

    robot_body = Circle((0, 0), 50, color='orange', alpha=0.7)
    trail_line, = ax1.plot([], [], 'g-', linewidth=1, alpha=0.5, label='Trail')
    heading_arrow_ref = [None]  # Use list to store reference

    ax1.add_patch(robot_body)
    ax1.set_aspect('equal')
    ax1.grid(True, alpha=0.3)
    ax1.legend()
    ax1.set_xlabel('X (mm)')
    ax1.set_ylabel('Y (mm)')
    ax1.set_title('Robot Path Following')

    # Info text
    info_text = ax1.text(0.02, 0.98, '', transform=ax1.transAxes,
                        verticalalignment='top', fontfamily='monospace',
                        bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))

    # Time plot
    time_line, = ax2.plot([], [], 'b-', label='Position Error')
    ax2.set_xlabel('Time (s)')
    ax2.set_ylabel('Distance to Target (mm)')
    ax2.set_title('Error over Time')
    ax2.grid(True, alpha=0.3)
    ax2.legend()

    def init():
        return robot_body, trail_line, info_text, time_line

    def update(frame):
        # Run simulation step
        running = sim.step(CONTROL_DT)

        if not running:
            return robot_body, trail_line, info_text, time_line

        # Update robot position
        robot_body.center = (sim.state.x, sim.state.y)

        # Update heading arrow
        if heading_arrow_ref[0] is not None:
            heading_arrow_ref[0].remove()

        heading_rad = np.deg2rad(sim.state.heading)
        dx = 60 * np.cos(heading_rad)
        dy = 60 * np.sin(heading_rad)
        heading_arrow_ref[0] = FancyArrow(sim.state.x, sim.state.y, dx, dy,
                                          width=20, color='red', alpha=0.8)
        ax1.add_patch(heading_arrow_ref[0])

        # Update trail
        trail_line.set_data(sim.history_x, sim.history_y)

        # Update info text
        elapsed = sim.current_time - sim.start_time
        dist_to_target = np.sqrt((sim.target_final_x - sim.state.x)**2 +
                                (sim.target_final_y - sim.state.y)**2)
        info_text.set_text(f'Time: {elapsed:.2f}s\n'
                          f'Phase: {sim.phase}\n'
                          f'Pos: ({sim.state.x:.0f}, {sim.state.y:.0f})\n'
                          f'Heading: {sim.state.heading:.1f}°\n'
                          f'PWM: ({sim.pwm_a}, {sim.pwm_b})\n'
                          f'Error: {dist_to_target:.1f}mm')

        # Update time plot
        errors = [np.sqrt((sim.target_final_x - x)**2 + (sim.target_final_y - y)**2)
                 for x, y in zip(sim.history_x, sim.history_y)]
        time_line.set_data(sim.history_time, errors)
        ax2.relim()
        ax2.autoscale_view()

        # Auto-scale path plot
        if len(sim.history_x) > 0:
            margin = 200
            all_x = [seg.startX for seg in segments] + [seg.endX for seg in segments] + sim.history_x
            all_y = [seg.startY for seg in segments] + [seg.endY for seg in segments] + sim.history_y
            ax1.set_xlim(min(all_x) - margin, max(all_x) + margin)
            ax1.set_ylim(min(all_y) - margin, max(all_y) + margin)

        return robot_body, trail_line, info_text, time_line

    # Calculate total frames (run for target time + 1 second margin)
    total_frames = int((TARGET_RUN_TIME_SEC + 1.0) / CONTROL_DT)

    anim = animation.FuncAnimation(fig, update, init_func=init,
                                  frames=total_frames, interval=CONTROL_DT*1000,
                                  blit=False, repeat=False)

    plt.tight_layout()
    plt.show()

    return sim


# ==================== Main ====================
if __name__ == "__main__":
    print("=== Robot Tour Curve Simulator ===")
    print(f"Move sequence: {MOVE_SEQUENCE}")
    print(f"Target time: {TARGET_RUN_TIME_SEC}s")
    print()

    # Generate path
    segments, total_length = generate_smooth_path(MOVE_SEQUENCE)
    print(f"\nGenerated {len(segments)} segments")

    # Run simulation with animation
    sim = animate_robot(segments, total_length)
