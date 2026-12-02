"""Scheduled oncoming vehicles and the urban storm transition."""
from functools import lru_cache
from types import SimpleNamespace

import carla


class UrbanTraffic:
    def __init__(self, world, tracks, owned):
        from .run import transform_from
        self.cars = []
        models = ['vehicle.audi.a2', 'vehicle.tesla.model3', 'vehicle.lincoln.mkz_2020']
        for i, track in enumerate(tracks):
            bp = world.get_blueprint_library().find(models[i % len(models)])
            bp.set_attribute('role_name', f'oncoming_{i+1}')
            actor = world.spawn_actor(bp, transform_from(track['spawn']))
            owned.append(actor)
            actor.apply_control(carla.VehicleControl(brake=1.))
            self.cars.append(dict(actor=actor, track=track, phase='waiting', origin=transform_from(track['spawn']).location))

    def update(self, t):
        for item in self.cars:
            car, track = item['actor'], item['track']
            if item['phase'] == 'waiting' and t >= track['start_s']:
                car.apply_control(carla.VehicleControl())
                car.enable_constant_velocity(carla.Vector3D(x=3.))
                item['phase'] = 'moving'
            if item['phase'] == 'moving' and t >= track['start_s'] + track['duration_s']:
                car.disable_constant_velocity()
                car.apply_control(carla.VehicleControl(brake=1.))
                item['phase'] = 'stopped'

    def snapshot(self):
        return [dict(phase=x['phase'], displacement_m=x['actor'].get_location().distance(x['origin']))
                for x in self.cars]


# Each contrast changes only its specified group of CARLA weather fields.
FACTORS = {
    'night': {'sun_altitude_angle': -45.},
    'rain': {'cloudiness': 100., 'precipitation': 100., 'precipitation_deposits': 100., 'wetness': 100.},
    'fog': {'fog_density': 100., 'fog_distance': 0., 'fog_falloff': 0.},
}
OBSTRUCTIONS = {'blackout_short': .20, 'blackout_long': 1.0}
CONDITIONS = ('clear', 'night', 'rain', 'fog', 'night_rain', 'night_fog', 'rain_fog', 'storm', *OBSTRUCTIONS)


def apply_visibility(world, condition):
    factors = FACTORS if condition == 'storm' else condition.split('_')
    weather = world.get_weather()
    for factor in factors:
        for field, value in FACTORS[factor].items():
            setattr(weather, field, value)
    world.set_weather(weather)

@lru_cache(maxsize=2)
def opaque_bgra(width, height):
    return bytes((0, 0, 0, 255)) * (width * height)


def obstructed_image(image):
    return SimpleNamespace(frame=image.frame, timestamp=image.timestamp, width=image.width,
                           height=image.height, raw_data=opaque_bgra(image.width, image.height))
