from pid import PID


class FlightController:

    def __init__(
        self,
        hover_pwm
    ):

        self.hover_pwm = hover_pwm

        self.target_roll = 0.0
        self.target_pitch = 0.0
        self.target_yaw = 0.0

        self.roll_pid = PID(
            kp=4.0,
            ki=0.5,
            kd=1.5
        )

        self.pitch_pid = PID(
            kp=4.0,
            ki=0.5,
            kd=1.5
        )

        self.yaw_pid = PID(
            kp=1.0,
            ki=0.05,
            kd=0.2
        )

    def set_target_angles(
        self,
        roll,
        pitch,
        yaw
    ):

        self.target_roll = roll
        self.target_pitch = pitch
        self.target_yaw = yaw

    def update(
        self,
        physics,
        dt
    ):

        roll_error = (
            self.target_roll -
            physics.roll
        )

        pitch_error = (
            self.target_pitch -
            physics.pitch
        )

        yaw_error = (
            self.target_yaw -
            physics.yaw
        )

        roll_output = self.roll_pid.update(
            roll_error,
            dt
        )

        pitch_output = self.pitch_pid.update(
            pitch_error,
            dt
        )

        yaw_output = self.yaw_pid.update(
            yaw_error,
            dt
        )

        motor_pwm = [

            self.hover_pwm +
            roll_output +
            pitch_output +
            yaw_output,

            self.hover_pwm -
            roll_output +
            pitch_output -
            yaw_output,

            self.hover_pwm +
            roll_output -
            pitch_output -
            yaw_output,

            self.hover_pwm -
            roll_output -
            pitch_output +
            yaw_output
        ]

        return motor_pwm
