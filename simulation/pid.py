class PID:

    def __init__(
        self,
        kp,
        ki,
        kd,
        limit=50
    ):

        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.limit = limit

        self.integral = 0.0
        self.last_error = 0.0

    def reset(self):

        self.integral = 0.0
        self.last_error = 0.0

    def update(self, error, dt):

        self.integral += error * dt

        self.integral = max(
            -self.limit,
            min(self.limit, self.integral)
        )

        derivative = (
            error - self.last_error
        ) / dt

        output = (
            self.kp * error +
            self.ki * self.integral +
            self.kd * derivative
        )

        output = max(
            -self.limit,
            min(self.limit, output)
        )

        self.last_error = error

        return output
