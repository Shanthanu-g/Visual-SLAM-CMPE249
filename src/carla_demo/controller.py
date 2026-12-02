"""One fixed Pure Pursuit implementation used by both localization arms."""
import math
import numpy as np
from .geometry import rear_position, yaw


class PurePursuit:
    def __init__(self, route, config):
        self.route, self.config = route, config
        self.segment, self.integral = 0, 0.

    def command(self, pose, speed, dt):
        point = rear_position(pose, self.config['rear_axle_x_m'])
        progress, _, index = self.route.project(point, max(0, self.segment - 5), self.segment + 60)
        self.segment = max(self.segment, index)
        target = self.route.at(progress + self.config['lookahead_m'])
        delta = target - point
        heading = yaw(pose)
        lateral = -math.sin(heading) * delta[0] + math.cos(heading) * delta[1]
        curvature = 2 * lateral / max(float(delta @ delta), 0.1)
        steering = math.atan(self.config['wheelbase_m'] * curvature) / math.radians(self.config['max_steer_deg'])
        error = self.config['speed_mps'] - speed
        self.integral = float(np.clip(self.integral + error * dt, -1., 1.))
        effort = self.config['speed_kp'] * error + self.config['speed_ki'] * self.integral
        return {'steer': float(np.clip(steering, -1, 1)),
                'throttle': float(np.clip(effort, 0, 0.5)), 'brake': float(np.clip(-effort, 0, 1))}
