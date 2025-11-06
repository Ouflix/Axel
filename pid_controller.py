"""
PID Controller for Robot Applications

A flexible PID (Proportional-Integral-Derivative) controller implementation
optimized for robotics applications such as motor control, line following,
position control, and velocity regulation.
"""

import time
from typing import Optional, Tuple


class PIDController:
    """
    PID Controller for precise control systems.

    The PID controller calculates an output based on the error between
    a desired setpoint and measured process variable using three terms:
    - Proportional (P): Reacts to current error
    - Integral (I): Reacts to accumulated past errors
    - Derivative (D): Reacts to rate of error change

    Attributes:
        kp (float): Proportional gain
        ki (float): Integral gain
        kd (float): Derivative gain
        setpoint (float): Desired target value
        output_limits (tuple): Min and max output values (min, max)
    """

    def __init__(
        self,
        kp: float = 1.0,
        ki: float = 0.0,
        kd: float = 0.0,
        setpoint: float = 0.0,
        output_limits: Optional[Tuple[float, float]] = None,
        sample_time: Optional[float] = None
    ):
        """
        Initialize PID controller.

        Args:
            kp: Proportional gain coefficient
            ki: Integral gain coefficient
            kd: Derivative gain coefficient
            setpoint: Target value to achieve
            output_limits: Tuple of (min, max) output values for clamping
            sample_time: Fixed time interval between updates (seconds)
        """
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint

        # Internal state variables
        self._integral = 0.0
        self._last_error = 0.0
        self._last_time = None
        self._last_output = 0.0

        # Output limits for anti-windup
        self.output_limits = output_limits

        # Sample time (fixed update interval)
        self.sample_time = sample_time
        self._last_update_time = None

    def update(self, measured_value: float, dt: Optional[float] = None) -> float:
        """
        Calculate PID output based on measured value.

        Args:
            measured_value: Current measured process variable
            dt: Time delta since last update (seconds). If None, will be calculated.

        Returns:
            Control output value
        """
        current_time = time.time()

        # Handle sample time enforcement
        if self.sample_time is not None and self._last_update_time is not None:
            if (current_time - self._last_update_time) < self.sample_time:
                return self._last_output

        # Calculate time delta
        if dt is None:
            if self._last_time is not None:
                dt = current_time - self._last_time
            else:
                dt = 0.0

        self._last_time = current_time
        self._last_update_time = current_time

        # Calculate error
        error = self.setpoint - measured_value

        # Proportional term
        p_term = self.kp * error

        # Integral term (with anti-windup)
        if dt > 0:
            self._integral += error * dt

            # Anti-windup: clamp integral if output limits are set
            if self.output_limits is not None:
                min_out, max_out = self.output_limits
                # Calculate max integral contribution
                max_integral = (max_out - p_term) / self.ki if self.ki != 0 else float('inf')
                min_integral = (min_out - p_term) / self.ki if self.ki != 0 else float('-inf')
                self._integral = max(min_integral, min(max_integral, self._integral))

        i_term = self.ki * self._integral

        # Derivative term
        if dt > 0:
            derivative = (error - self._last_error) / dt
        else:
            derivative = 0.0

        d_term = self.kd * derivative
        self._last_error = error

        # Calculate total output
        output = p_term + i_term + d_term

        # Apply output limits
        if self.output_limits is not None:
            min_out, max_out = self.output_limits
            output = max(min_out, min(max_out, output))

        self._last_output = output
        return output

    def set_tunings(self, kp: float, ki: float, kd: float):
        """
        Update PID tuning parameters.

        Args:
            kp: New proportional gain
            ki: New integral gain
            kd: New derivative gain
        """
        self.kp = kp
        self.ki = ki
        self.kd = kd

    def set_setpoint(self, setpoint: float):
        """
        Update target setpoint.

        Args:
            setpoint: New target value
        """
        self.setpoint = setpoint

    def reset(self):
        """Reset controller internal state."""
        self._integral = 0.0
        self._last_error = 0.0
        self._last_time = None
        self._last_output = 0.0
        self._last_update_time = None

    def get_components(self) -> Tuple[float, float, float]:
        """
        Get individual PID components from last update.

        Returns:
            Tuple of (P_term, I_term, D_term)
        """
        p_term = self.kp * self._last_error
        i_term = self.ki * self._integral

        # D term requires recalculation
        if self._last_time is not None:
            current_time = time.time()
            dt = current_time - self._last_time
            if dt > 0:
                # Note: This is approximate since error changed
                d_term = self.kd * (self._last_error / dt) if dt > 0 else 0.0
            else:
                d_term = 0.0
        else:
            d_term = 0.0

        return (p_term, i_term, d_term)

    def set_output_limits(self, min_output: float, max_output: float):
        """
        Set output limits for the controller.

        Args:
            min_output: Minimum output value
            max_output: Maximum output value
        """
        if min_output > max_output:
            raise ValueError("min_output must be less than max_output")
        self.output_limits = (min_output, max_output)

    @property
    def integral(self) -> float:
        """Get current integral term value."""
        return self._integral

    @property
    def error(self) -> float:
        """Get last error value."""
        return self._last_error


class RobotMotorPID:
    """
    Specialized PID controller for robot motor control.

    Provides convenience methods for common robot motor control scenarios
    like differential drive, velocity control, and position control.
    """

    def __init__(
        self,
        kp: float = 1.0,
        ki: float = 0.0,
        kd: float = 0.0,
        max_speed: float = 100.0
    ):
        """
        Initialize motor PID controller.

        Args:
            kp: Proportional gain
            ki: Integral gain
            kd: Derivative gain
            max_speed: Maximum motor speed (will set output limits to [-max_speed, max_speed])
        """
        self.pid = PIDController(
            kp=kp,
            ki=ki,
            kd=kd,
            output_limits=(-max_speed, max_speed)
        )
        self.max_speed = max_speed

    def compute_motor_speed(self, target: float, current: float, dt: Optional[float] = None) -> float:
        """
        Compute motor speed correction.

        Args:
            target: Target value (position, velocity, etc.)
            current: Current measured value
            dt: Time delta (optional)

        Returns:
            Motor speed command
        """
        self.pid.setpoint = target
        return self.pid.update(current, dt)

    def reset(self):
        """Reset controller state."""
        self.pid.reset()
