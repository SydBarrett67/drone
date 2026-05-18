import math
import pygame
import matplotlib

matplotlib.use("TkAgg")

import matplotlib.pyplot as plt

from drone import Drone
from input_handler import InputHandler

# =========================
# DRONE
# =========================

drone = Drone()

# =========================
# INPUT
# =========================

input_handler = InputHandler()

# =========================
# SIMULATION
# =========================

dt = 0.001

time = 0
plot_timer = 0

# =========================
# DATA
# =========================

times = []

roll_data = []
pitch_data = []
yaw_data = []

x_data = []
y_data = []
z_data = []

# =========================
# PLOT
# =========================

plt.ion()

fig, (
    ax_roll,
    ax_pitch,
    ax_yaw,
    ax_position
) = plt.subplots(
    4,
    1,
    sharex=True
)

line_roll, = ax_roll.plot([], [])
line_pitch, = ax_pitch.plot([], [])
line_yaw, = ax_yaw.plot([], [])

line_x, = ax_position.plot([], [], label="X")
line_y, = ax_position.plot([], [], label="Y")
line_z, = ax_position.plot([], [], label="Z")

# =========================
# AXES
# =========================

for ax, label in zip(
    [ax_roll, ax_pitch, ax_yaw],
    ["ROLL", "PITCH", "YAW"]
):

    ax.set_ylabel(label)

    ax.grid(True)

ax_position.set_ylabel("POSITION")
ax_position.set_xlabel("TIME")

ax_position.grid(True)
ax_position.legend()

ax_roll.set_title("DRONE SIMULATION")

# =========================
# MAIN LOOP
# =========================

while input_handler.running:

    # =====================
    # INPUT
    # =====================

    input_handler.update(dt)

    drone.set_target_angles(
        roll=input_handler.target_roll,
        pitch=input_handler.target_pitch,
        yaw=input_handler.target_yaw
    )

    # =====================
    # DRONE UPDATE
    # =====================

    drone.update(dt)

    physics = drone.physics

    # =====================
    # SPEED
    # =====================

    speed = math.sqrt(
        physics.vx**2 +
        physics.vy**2 +
        physics.vz**2
    )

    speed_kmh = speed * 3.6

    horizontal_speed = math.sqrt(
        physics.vx**2 +
        physics.vy**2
    )

    vertical_speed = physics.vz

    # =====================
    # SAVE DATA
    # =====================

    times.append(time)

    roll_data.append(
        math.degrees(physics.roll)
    )

    pitch_data.append(
        math.degrees(physics.pitch)
    )

    yaw_data.append(
        math.degrees(physics.yaw)
    )

    x_data.append(physics.x)
    y_data.append(physics.y)
    z_data.append(physics.z)

    # =====================
    # DEBUG
    # =====================

    print("-" * 60)

    print(
        f"ROLL:  {math.degrees(physics.roll):.2f}° | "
        f"PITCH: {math.degrees(physics.pitch):.2f}° | "
        f"YAW:   {math.degrees(physics.yaw):.2f}°"
    )

    print(
        f"POS X:{physics.x:.2f} "
        f"Y:{physics.y:.2f} "
        f"Z:{physics.z:.2f}"
    )

    print(
        f"VEL X:{physics.vx:.2f} "
        f"Y:{physics.vy:.2f} "
        f"Z:{physics.vz:.2f}"
    )

    print(
        f"SPEED: {speed:.2f} m/s "
        f"({speed_kmh:.2f} km/h)"
    )

    print(
        f"HORIZONTAL: {horizontal_speed:.2f} m/s | "
        f"VERTICAL: {vertical_speed:.2f} m/s"
    )

    # =====================
    # PLOT UPDATE
    # =====================

    plot_timer += dt

    if plot_timer >= 0.05:

        plot_timer = 0

        # Rotation

        line_roll.set_xdata(times)
        line_roll.set_ydata(roll_data)

        line_pitch.set_xdata(times)
        line_pitch.set_ydata(pitch_data)

        line_yaw.set_xdata(times)
        line_yaw.set_ydata(yaw_data)

        # Position

        line_x.set_xdata(times)
        line_x.set_ydata(x_data)

        line_y.set_xdata(times)
        line_y.set_ydata(y_data)

        line_z.set_xdata(times)
        line_z.set_ydata(z_data)

        # Rescale

        for ax in [
            ax_roll,
            ax_pitch,
            ax_yaw,
            ax_position
        ]:

            ax.relim()
            ax.autoscale_view()

        # Refresh

        fig.canvas.draw()
        fig.canvas.flush_events()

    # =====================
    # TIME
    # =====================

    time += dt

# =========================
# END
# =========================

pygame.quit()

plt.ioff()
plt.show()