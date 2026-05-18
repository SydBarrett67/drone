import math

from motor import Motor
from physics import DronePhysics
from controller import FlightController


class Drone:

    def __init__(self):

        self.kv = 2300
        self.volt = 11.1

        self.weight = 0.240

        self.thrust_coeff = 3.61e-9
        self.yaw_coeff = 5e-6

        self.inertia = 0.00033

        self.arm_length = 0.07

        hover_total_thrust = (
            self.weight * 9.81
        )

        hover_thrust_per_motor = (
            hover_total_thrust / 4
        )

        hover_rpm = math.sqrt(
            hover_thrust_per_motor /
            self.thrust_coeff
        )

        self.hover_pwm = (
            1000 +
            hover_rpm /
            (
                self.kv *
                self.volt
            )
            * 1000
        )

        self.motors = [

            Motor(
                kv=self.kv,
                volt=self.volt,
                thrust_coeff=self.thrust_coeff
            )

            for _ in range(4)
        ]

        for motor in self.motors:

            motor.pwm = self.hover_pwm
            motor.rpm = hover_rpm
            motor.thrust = hover_thrust_per_motor

        self.physics = DronePhysics(
            inertia=self.inertia,
            arm_length=self.arm_length,
            yaw_coeff=self.yaw_coeff,
            weight=self.weight
        )

        self.controller = FlightController(
            hover_pwm=self.hover_pwm
        )

    def set_target_angles(
        self,
        roll,
        pitch,
        yaw
    ):

        self.controller.set_target_angles(
            roll,
            pitch,
            yaw
        )

    def update(
        self,
        dt
    ):

        motor_pwm = self.controller.update(
            self.physics,
            dt
        )

        for motor, pwm in zip(
            self.motors,
            motor_pwm
        ):

            motor.update(
                pwm,
                dt
            )

        self.physics.update(
            self.motors,
            dt
        )
