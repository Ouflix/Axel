"""
Example usage of PID Controller for various robot applications.

This file demonstrates practical examples of using the PID controller
for common robotics tasks.
"""

import time
import math
from pid_controller import PIDController, RobotMotorPID


def example_line_following():
    """
    Example: Line following robot using PID for steering correction.

    Simulates a robot following a line using a sensor that measures
    deviation from the center of the line.
    """
    print("=== Line Following Example ===\n")

    # Create PID controller for steering
    # Tuned for line following: responsive but not oscillating
    pid = PIDController(
        kp=1.5,      # Proportional: main steering correction
        ki=0.1,      # Integral: corrects steady-state offset
        kd=0.05,     # Derivative: reduces oscillation
        setpoint=0,  # Target: center of line (0 deviation)
        output_limits=(-100, 100)  # Steering range
    )

    # Simulate line following
    print("Sensor Reading | Error | Steering Correction")
    print("-" * 50)

    # Simulated sensor readings (deviation from center)
    sensor_readings = [15, 12, 8, 5, 2, 0, -1, 0, 0, 3, 7, 10]

    for reading in sensor_readings:
        # Calculate steering correction
        steering = pid.update(reading, dt=0.1)

        print(f"{reading:14.1f} | {pid.error:5.1f} | {steering:19.1f}")
        time.sleep(0.05)  # Simulate update rate

    print()


def example_velocity_control():
    """
    Example: Motor velocity control with PID.

    Demonstrates controlling a motor to maintain a constant velocity
    despite varying loads.
    """
    print("=== Velocity Control Example ===\n")

    # Target velocity
    target_velocity = 50.0  # units/second

    # Create PID controller
    pid = PIDController(
        kp=2.0,
        ki=0.5,
        kd=0.1,
        setpoint=target_velocity,
        output_limits=(0, 100)  # Motor power range
    )

    # Simulate motor with varying load
    current_velocity = 0.0

    print("Time (s) | Target | Current | Motor Power | Error")
    print("-" * 60)

    for t in range(20):
        # Calculate motor power needed
        motor_power = pid.update(current_velocity, dt=0.1)

        # Simulate motor response (simplified physics)
        # Motor accelerates but has some resistance
        acceleration = motor_power * 0.8 - current_velocity * 0.1
        current_velocity += acceleration * 0.1

        # Add some disturbance at t=10
        if t == 10:
            current_velocity -= 10  # Simulate sudden load

        print(f"{t*0.1:8.1f} | {target_velocity:6.1f} | "
              f"{current_velocity:7.1f} | {motor_power:11.1f} | "
              f"{pid.error:5.1f}")

        time.sleep(0.05)

    print()


def example_differential_drive():
    """
    Example: Differential drive robot with separate PIDs for each motor.

    Shows how to use two PID controllers to control a two-wheeled robot
    for going straight or turning.
    """
    print("=== Differential Drive Example ===\n")

    # Create PID controllers for left and right motors
    left_motor = RobotMotorPID(kp=1.5, ki=0.2, kd=0.1, max_speed=100)
    right_motor = RobotMotorPID(kp=1.5, ki=0.2, kd=0.1, max_speed=100)

    # Target: Go straight at 50 speed
    target_speed = 50.0

    # Simulate encoders
    left_speed = 0.0
    right_speed = 0.0

    print("Time | Left Target | Left Current | Left Power | Right Target | Right Current | Right Power")
    print("-" * 95)

    for t in range(15):
        # Add some asymmetry (e.g., one motor is slightly weaker)
        if t > 5:
            right_speed *= 0.95  # Right motor has more friction

        # Compute motor powers
        left_power = left_motor.compute_motor_speed(target_speed, left_speed, dt=0.1)
        right_power = right_motor.compute_motor_speed(target_speed, right_speed, dt=0.1)

        # Simulate motor response
        left_speed += (left_power - left_speed) * 0.3
        right_speed += (right_power - right_speed) * 0.3

        print(f"{t:4d} | {target_speed:11.1f} | {left_speed:12.1f} | "
              f"{left_power:10.1f} | {target_speed:12.1f} | "
              f"{right_speed:13.1f} | {right_power:11.1f}")

        time.sleep(0.05)

    print()


def example_position_control():
    """
    Example: Position control for robot arm or servo.

    Demonstrates using PID to control position (e.g., arm angle, servo position).
    """
    print("=== Position Control Example ===\n")

    # Target position
    target_position = 90.0  # degrees

    # Create PID controller
    pid = PIDController(
        kp=3.0,      # Strong proportional response
        ki=0.05,     # Small integral to eliminate steady-state error
        kd=1.5,      # Strong derivative to prevent overshoot
        setpoint=target_position,
        output_limits=(-50, 50)  # Velocity limits
    )

    # Simulate servo/motor
    current_position = 0.0
    velocity = 0.0

    print("Time (s) | Target | Current | Velocity | Error")
    print("-" * 55)

    for t in range(30):
        # Calculate required velocity
        control_velocity = pid.update(current_position, dt=0.1)

        # Simple physics simulation
        velocity = control_velocity
        current_position += velocity * 0.1

        print(f"{t*0.1:8.1f} | {target_position:6.1f} | "
              f"{current_position:7.1f} | {velocity:8.1f} | "
              f"{pid.error:5.1f}")

        time.sleep(0.05)

        # Check if reached target
        if abs(pid.error) < 0.5:
            print("\nTarget reached!")
            break

    print()


def example_advanced_tuning():
    """
    Example: Demonstrates how to tune PID parameters and monitor performance.
    """
    print("=== PID Tuning Example ===\n")

    target = 100.0

    # Try different tuning parameters
    tunings = [
        ("Only P (oscillates)", 2.0, 0.0, 0.0),
        ("P + D (dampened)", 2.0, 0.0, 0.5),
        ("P + I + D (optimal)", 2.0, 0.2, 0.5),
    ]

    for name, kp, ki, kd in tunings:
        print(f"\n{name} - Kp={kp}, Ki={ki}, Kd={kd}")
        print("-" * 50)

        pid = PIDController(
            kp=kp, ki=ki, kd=kd,
            setpoint=target,
            output_limits=(0, 200)
        )

        current = 0.0
        print("Time | Current | Control | Error")

        for t in range(10):
            control = pid.update(current, dt=0.1)
            current += control * 0.05  # Simulate system response

            print(f"{t:4d} | {current:7.1f} | {control:7.1f} | {pid.error:5.1f}")

            if abs(pid.error) < 1.0:
                print("Converged!")
                break

        print()


def main():
    """Run all examples."""
    print("\n" + "="*60)
    print("PID Controller Examples for Robotics")
    print("="*60 + "\n")

    try:
        example_line_following()
        time.sleep(0.5)

        example_velocity_control()
        time.sleep(0.5)

        example_differential_drive()
        time.sleep(0.5)

        example_position_control()
        time.sleep(0.5)

        example_advanced_tuning()

        print("\n" + "="*60)
        print("All examples completed successfully!")
        print("="*60 + "\n")

    except KeyboardInterrupt:
        print("\n\nExamples interrupted by user.")


if __name__ == "__main__":
    main()
