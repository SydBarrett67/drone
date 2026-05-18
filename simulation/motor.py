class Motor:

    def __init__(
        self,
        kv,
        volt,
        thrust_coeff,
        response_time=0.08
    ):

        self.kv = kv
        self.volt = volt

        self.k = thrust_coeff

        self.response_time = response_time

        self.pwm = 1000

        self.rpm = 0.0
        self.thrust = 0.0

    def pwm_to_rpm(self, pwm):

        return (
            (pwm - 1000)
            / 1000
            * self.kv
            * self.volt
        )

    def rpm_to_thrust(self, rpm):

        return self.k * rpm**2

    def update(
        self,
        target_pwm,
        dt
    ):

        self.pwm = max(
            1000,
            min(2000, target_pwm)
        )

        target_rpm = self.pwm_to_rpm(
            self.pwm
        )

        self.rpm += (
            (
                target_rpm -
                self.rpm
            )
            *
            dt /
            self.response_time
        )

        self.thrust = self.rpm_to_thrust(
            self.rpm
        )
