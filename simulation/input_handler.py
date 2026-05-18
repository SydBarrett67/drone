import math
import pygame


class InputHandler:

    def __init__(self):

        pygame.init()

        self.window = pygame.display.set_mode(
            (300, 300)
        )

        pygame.display.set_caption(
            "Drone Simulator"
        )

        self.target_roll = 0.0
        self.target_pitch = 0.0
        self.target_yaw = 0.0

        self.max_angle = math.radians(35)

        self.yaw_speed = math.radians(60)

        self.running = True

    def update(
        self,
        dt
    ):

        for event in pygame.event.get():

            if event.type == pygame.QUIT:

                self.running = False

        keys = pygame.key.get_pressed()

        if keys[pygame.K_w]:

            self.target_pitch = (
                self.max_angle
            )

        elif keys[pygame.K_s]:

            self.target_pitch = (
                -self.max_angle
            )

        else:

            self.target_pitch = 0.0

        if keys[pygame.K_a]:

            self.target_roll = (
                self.max_angle
            )

        elif keys[pygame.K_d]:

            self.target_roll = (
                -self.max_angle
            )

        else:

            self.target_roll = 0.0

        if keys[pygame.K_q]:

            self.target_yaw += (
                self.yaw_speed * dt
            )

        if keys[pygame.K_e]:

            self.target_yaw -= (
                self.yaw_speed * dt
            )
