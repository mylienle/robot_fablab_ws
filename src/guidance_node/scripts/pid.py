#!/usr/bin/env python3
"""PID controller for guidance node."""


class PID:
    def __init__(self):
        self.last_value = 0.0
        self.dt = 0.1
        self.current_time = 0.0
        self.last_time = 0.0
        self.derivate = 0.0
        self.filter_derivate = 0.0

    def pid(self, error, kp, kd, clock):
        self.current_time = clock.now().nanoseconds / 1e9
        self.dt = (self.current_time - self.last_time) if self.last_time > 0 else 0.01
        if self.dt < 0.001:
            self.dt = 0.001
        self.derivate = (error - self.last_value) / self.dt
        alpha_d = 0.2
        self.filter_derivate = alpha_d * self.derivate + (1 - alpha_d) * self.filter_derivate
        self.last_value = error
        self.last_time = self.current_time
        return kp * error + kd * self.derivate
