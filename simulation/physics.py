import math


class DronePhysics:

    def __init__(
        self,
        inertia,
        arm_length,
        yaw_coeff,
        weight,
        gravity=9.81,
        angular_damping=0.15,
        linear_damping=0.4
    ):

        self.inertia = inertia
        self.arm_length = arm_length
        self.yaw_coeff = yaw_coeff
        self.weight = weight

        self.gravity = gravity

        self.angular_damping = angular_damping
        self.linear_damping = linear_damping

        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0

        self.roll_rate = 0.0
        self.pitch_rate = 0.0
        self.yaw_rate = 0.0

        self.x = 0.0
        self.y = 0.0
        self.z = 0.0

        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0

        self.ax = 0.0
        self.ay = 0.0
        self.az = 0.0

    def update(
        self,
        motors,
        dt
    ):

        self.update_rotation(
            motors,
            dt
        )

        self.update_translation(
            motors,
            dt
        )

    def update_rotation(
        self,
        motors,
        dt
    ):

        fl = motors[0].thrust
        fr = motors[1].thrust
        rl = motors[2].thrust
        rr = motors[3].thrust

        roll_torque = (
            (
                fl +
                rl
            )
            -
            (
                fr +
                rr
            )
        ) * self.arm_length

        roll_acceleration = (
            roll_torque /
            self.inertia
        )

        self.roll_rate += (
            roll_acceleration *
            dt
        )

        self.roll_rate *= (
            1 -
            self.angular_damping * dt
        )

        self.roll += (
            self.roll_rate *
            dt
        )

        pitch_torque = (
            (
                fl +
                fr
            )
            -
            (
                rl +
                rr
            )
        ) * self.arm_length

        pitch_acceleration = (
            pitch_torque /
            self.inertia
        )

        self.pitch_rate += (
            pitch_acceleration *
            dt
        )

        self.pitch_rate *= (
            1 -
            self.angular_damping * dt
        )

        self.pitch += (
            self.pitch_rate *
            dt
        )

        ccw = (
            motors[0].rpm**2 +
            motors[3].rpm**2
        )

        cw = (
            motors[1].rpm**2 +
            motors[2].rpm**2
        )

        yaw_torque = (
            ccw -
            cw
        ) * self.yaw_coeff

        yaw_acceleration = (
            yaw_torque /
            self.inertia
        )

        self.yaw_rate += (
            yaw_acceleration *
            dt
        )

        self.yaw_rate *= (
            1 -
            self.angular_damping * dt
        )

        self.yaw += (
            self.yaw_rate *
            dt
        )

        while self.yaw > math.pi:
            self.yaw -= 2 * math.pi

        while self.yaw < -math.pi:
            self.yaw += 2 * math.pi

    def update_translation(
        self,
        motors,
        dt
    ):

        total_thrust = sum(
            motor.thrust
            for motor in motors
        )

        self.ax = (
            math.sin(self.pitch)
            *
            total_thrust
            /
            self.weight
        )

        self.ay = (
            -math.sin(self.roll)
            *
            total_thrust
            /
            self.weight
        )

        self.az = (
            total_thrust
            /
            self.weight
            -
            self.gravity
        )

        self.vx += self.ax * dt
        self.vy += self.ay * dt
        self.vz += self.az * dt

        self.vx *= (
            1 -
            self.linear_damping * dt
        )

        self.vy *= (
            1 -
            self.linear_damping * dt
        )

        self.vz *= (
            1 -
            self.linear_damping * dt
        )

        self.x += self.vx * dt
        self.y += self.vy * dt
        self.z += self.vz * dt
