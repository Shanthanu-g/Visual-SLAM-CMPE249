"""Controlled scenario overrides; controller gains are never scenario parameters."""
import copy
import hashlib
import json
import math
from pathlib import Path
import re

WEATHER_FIELDS = ('cloudiness', 'precipitation', 'precipitation_deposits', 'wind_intensity',
    'sun_azimuth_angle', 'sun_altitude_angle', 'fog_density', 'fog_distance', 'wetness',
    'fog_falloff', 'scattering_intensity', 'mie_scattering_scale', 'rayleigh_scattering_scale', 'dust_storm')


def load_configuration(base_path, scenario_path=None):
    config = json.loads(Path(base_path).read_text())
    scenario = {'id': 'baseline', 'label': 'Daylight baseline', 'weather_overrides': {}}
    if scenario_path is not None:
        supplied = json.loads(Path(scenario_path).read_text())
        unknown = set(supplied) - {'id', 'label', 'weather_overrides', 'speed_mps'}
        if unknown:
            raise ValueError(f'Scenario cannot override controller/vehicle/camera settings: {sorted(unknown)}')
        scenario.update(supplied)
    if not re.fullmatch(r'[a-z0-9_-]+', scenario['id']):
        raise ValueError('Scenario id must be a safe lowercase identifier')
    overrides = scenario['weather_overrides']
    if set(overrides) - set(WEATHER_FIELDS):
        raise ValueError('Unknown CARLA weather field')
    for key, value in overrides.items():
        if not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f'Non-finite weather parameter: {key}')
        if key in {'cloudiness', 'precipitation', 'precipitation_deposits', 'wetness', 'wind_intensity', 'fog_density', 'dust_storm'} and not 0 <= value <= 100:
            raise ValueError(f'Weather percentage outside [0, 100]: {key}')
        if key == 'sun_altitude_angle' and not -90 <= value <= 90:
            raise ValueError('Sun altitude outside [-90, 90]')
    speed = scenario.get('speed_mps', config['controller']['speed_mps'])
    if not isinstance(speed, (int, float)) or not math.isfinite(speed) or speed <= 0:
        raise ValueError('Target speed must be positive and finite')
    config['controller']['speed_mps'] = float(speed)
    scenario['speed_mps'] = float(speed)
    config['scenario'] = scenario
    return config


def controller_gains_hash(config):
    gains = copy.deepcopy(config['controller'])
    gains.pop('speed_mps')
    return hashlib.sha256(json.dumps(gains, sort_keys=True).encode()).hexdigest()


def build_weather(config, carla_module):
    # Copy a preset: mutating the shared ClearNoon object would contaminate later runs.
    weather = carla_module.WeatherParameters()
    preset = carla_module.WeatherParameters.ClearNoon
    for name in WEATHER_FIELDS:
        if hasattr(preset, name):
            setattr(weather, name, getattr(preset, name))
    for name, value in config['scenario']['weather_overrides'].items():
        if not hasattr(weather, name):
            raise ValueError(f'Weather field unsupported by installed CARLA: {name}')
        setattr(weather, name, float(value))
    return weather


def weather_record(weather):
    return {name: float(getattr(weather, name)) for name in WEATHER_FIELDS if hasattr(weather, name)}
