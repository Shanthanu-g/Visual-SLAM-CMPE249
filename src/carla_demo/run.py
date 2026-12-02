"""Synchronous, paired CARLA trials with a single shared Pure Pursuit controller."""
import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
import itertools
import math
import os
from pathlib import Path
import queue
import shutil
import subprocess
import sys
import time

import carla
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .controller import PurePursuit
from .geometry import Route, angle_error, rear_position, yaw
from .localization import OrbWorker
from .conditions import load_configuration, controller_gains_hash, build_weather, weather_record

PROJECT = Path(__file__).resolve().parents[2]


def save_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def connect(host, port=2000):
    hosts = [host] if host else []
    if not host:
        routes = json.loads(subprocess.check_output(['ip', '-j', 'route', 'show', 'default']))
        hosts += [r['gateway'] for r in routes if 'gateway' in r]
        hosts.append('127.0.0.1')
    errors = []
    for address in dict.fromkeys(hosts):
        client = carla.Client(address, port)
        client.set_timeout(15)
        try:
            version = client.get_server_version()
            if version != client.get_client_version():
                raise RuntimeError(f'CARLA client/server mismatch: {client.get_client_version()} / {version}')
            client.set_timeout(90)
            print(f'Connected CARLA {version} at {address}:{port}', flush=True)
            return client, address
        except RuntimeError as error:
            errors.append(f'{address}: {error}')
    raise RuntimeError('Could not connect to the CARLA server. ' + '; '.join(errors))


def transform_record(t):
    return dict(x=t.location.x, y=t.location.y, z=t.location.z,
                pitch=t.rotation.pitch, yaw=t.rotation.yaw, roll=t.rotation.roll)


def transform_from(record):
    return carla.Transform(carla.Location(x=record['x'], y=record['y'], z=record['z']),
                           carla.Rotation(pitch=record['pitch'], yaw=record['yaw'], roll=record['roll']))


def build_route(client, config, destination):
    agents = PROJECT / '.runtime/carla/CARLA_0.9.15/WindowsNoEditor/PythonAPI/carla'
    sys.path.insert(0, str(agents))
    from agents.navigation.global_route_planner import GlobalRoutePlanner
    world = client.get_world()
    if world.get_map().name.split('/')[-1] != config['map']:
        world = client.load_world(config['map'])
    road_map = world.get_map()
    planner = GlobalRoutePlanner(road_map, 1.0)
    spawns = road_map.get_spawn_points()
    candidates = []
    for a in range(min(len(spawns), 30)):
        for b in range(len(spawns)):
            if a == b:
                continue
            trace = planner.trace_route(spawns[a].location, spawns[b].location)
            points = []
            widths = []
            for waypoint, _ in trace:
                p = waypoint.transform.location
                value = [p.x, p.y, p.z]
                if not points or np.linalg.norm(np.array(value[:2]) - points[-1][:2]) > .05:
                    points.append(value)
                    widths.append(waypoint.lane_width)
            if len(points) < 3:
                continue
            route = Route(points)
            distance = route.arclength[-1]
            headings = np.unwrap(np.arctan2(route.vectors[:, 1], route.vectors[:, 0]))
            turn = abs(headings[-1] - headings[0])
            if 85 < distance < 125 and math.radians(65) < turn < math.radians(110):
                candidates.append((abs(distance - 105), a, b, points, widths, distance, turn))
        if len(candidates) > 10:
            break
    if not candidates:
        raise RuntimeError('No suitable deterministic demonstration route found')
    _, a, b, points, widths, distance, turn = min(candidates, key=lambda v: v[:3])
    result = {'map': config['map'], 'spawn_index': a, 'destination_index': b,
              'spawn': transform_record(spawns[a]), 'points': points, 'lane_widths': widths,
              'length_m': distance, 'heading_change_deg': math.degrees(turn),
              'selection': 'Town02 deterministic 85-125 m route with one net quarter-turn; no traffic'}
    save_json(destination, result)
    print(f'Route saved: {destination}, {distance:.1f} m, {math.degrees(turn):.1f} deg, spawns {a}->{b}')


def stereo_settings(camera, dt, path):
    fx = camera['width'] / (2 * math.tan(math.radians(camera['fov_deg']) / 2))
    lines = ['%YAML:1.0', 'File.version: "1.0"', 'Camera.type: "Rectified"']
    for name in ['Camera1', 'Camera2']:
        for key, value in dict(fx=fx, fy=fx, cx=camera['width'] / 2, cy=camera['height'] / 2).items():
            lines.append(f'{name}.{key}: {float(value)}')
    values = {'Camera.width': camera['width'], 'Camera.height': camera['height'],
              'Camera.fps': round(1 / dt), 'Camera.RGB': 0,
              'Stereo.b': camera['baseline_m'], 'Stereo.ThDepth': 40.0,
              'ORBextractor.nFeatures': 2500, 'ORBextractor.scaleFactor': 1.2,
              'ORBextractor.nLevels': 8, 'ORBextractor.iniThFAST': 20,
              'ORBextractor.minThFAST': 7, 'Viewer.KeyFrameSize': .05,
              'Viewer.KeyFrameLineWidth': 1.0, 'Viewer.GraphLineWidth': .9,
              'Viewer.PointSize': 2.0, 'Viewer.CameraSize': .08,
              'Viewer.CameraLineWidth': 3.0, 'Viewer.ViewpointX': 0.0,
              'Viewer.ViewpointY': -.7, 'Viewer.ViewpointZ': -1.8, 'Viewer.ViewpointF': 500.0}
    lines += [f'{key}: {value}' for key, value in values.items()]
    path.write_text('\n'.join(lines) + '\n')


def exact_frame(channel, frame):
    deadline = time.monotonic() + 30
    while True:
        item = channel.get(timeout=max(.001, deadline - time.monotonic()))
        if item.frame == frame:
            return item
        if item.frame > frame:
            raise RuntimeError(f'Camera skipped simulator frame {frame}: received {item.frame}')


def make_camera(world, vehicle, config, side, receive):
    bp = world.get_blueprint_library().find('sensor.camera.rgb')
    for key, value in {'image_size_x': config['width'], 'image_size_y': config['height'],
                       'fov': config['fov_deg'], 'sensor_tick': 0.0, 'gamma': 2.2,
                       'motion_blur_intensity': 0.0, 'lens_k': 0.0, 'lens_kcube': 0.0,
                       'lens_circle_multiplier': 0.0}.items():
        if bp.has_attribute(key):
            bp.set_attribute(key, str(value))
    mount = carla.Transform(carla.Location(x=config['x_m'], y=side * config['baseline_m'] / 2,
                                           z=config['z_m']))
    sensor = world.spawn_actor(bp, mount, attach_to=vehicle)
    sensor.listen(receive)
    return sensor, np.array(mount.get_matrix())


def record_image(image, row, arm, path, condition='baseline'):
    bgra = np.frombuffer(image.raw_data, np.uint8).reshape(image.height, image.width, 4)
    picture = Image.fromarray(bgra[:, :, :3][:, :, ::-1].copy())
    draw = ImageDraw.Draw(picture)
    try:
        font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 18)
    except OSError:
        font = ImageFont.load_default(size=18)
    draw.rectangle((0, 0, picture.width, 80), fill=(0, 0, 0))
    error = row['position_error_m']
    error_text = f'{error:.2f} m' if math.isfinite(error) else 'unavailable'
    draw.text((12, 5), f'{condition.upper()} | {arm.upper()} | t={row["time_s"]:.1f}s | {row["speed_mps"]:.1f} m/s', fill='white', font=font)
    draw.text((12, 30), f'Route progress {100*row["completion"]:.1f}% | cross-track {row["cross_track_m"]:+.2f} m', fill='white', font=font)
    draw.text((12, 55), f'ORB state {row["tracking_state"]} | localization error {error_text}', fill='white', font=font)
    if row.get('outcome'):
        draw.rectangle((0, picture.height - 40, picture.width, picture.height), fill='black')
        draw.text((12, picture.height - 30), f'OUTCOME: {row["outcome"]}', fill='white', font=font)
    picture.save(path, quality=85)


def run_trial(client, config, route_record, arm, output, live=False):
    output.mkdir(parents=True, exist_ok=False)
    images = output / 'frames'
    urban = config['scenario'].get('urban')
    blackout_s = config['scenario'].get('blackout_s', 0.)
    record = config.get('record_video', not live)
    if record:
        images.mkdir()
    route = Route(route_record['points'])
    dt = config['fixed_delta_seconds']
    settings_path = output / 'stereo.yaml'
    stereo_settings(config['camera'], 1 / 30 if live else dt, settings_path)
    world = client.get_world()
    if world.get_map().name.split('/')[-1] != config['map']:
        world = client.load_world(config['map'])
    original_settings = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = not live
    settings.fixed_delta_seconds = None if live else dt
    settings.substepping = True
    settings.max_substep_delta_time = .01
    settings.max_substeps = 10
    world.apply_settings(settings)
    world = client.reload_world(False)
    world.set_weather(build_weather(config, carla))
    save_json(output / 'weather.json', weather_record(world.get_weather()))
    world.set_pedestrians_seed(config['seed'])
    for light in world.get_actors().filter('traffic.traffic_light*'):
        light.set_state(carla.TrafficLightState.Green)
        light.freeze(True)
    actors, sensors, rows, collision_events, lane_events = [], [], [], [], []
    worker = traffic = None
    storm_at = None
    callback_id = None
    drive_started = drive_ended = None
    outcome = 'infrastructure_error'
    initialization = {'success': False, 'frames': 0, 'sim_seconds': 0.0}
    started = time.monotonic()
    try:
        bp = world.get_blueprint_library().find(config['vehicle'])
        bp.set_attribute('role_name', 'cmpe249_demo')
        if bp.has_attribute('color'):
            bp.set_attribute('color', '30,80,180')
        vehicle = world.spawn_actor(bp, transform_from(route_record['spawn']))
        actors.append(vehicle)
        physics = vehicle.get_physics_control()
        wheels = physics.wheels
        for wheel in wheels:
            if wheel.max_steer_angle > 0:
                wheel.max_steer_angle = config['controller']['max_steer_deg']
        physics.wheels = wheels
        physics.steering_curve = [carla.Vector2D(0, 1), carla.Vector2D(100, 1)]
        vehicle.apply_physics_control(physics)
        save_json(output / 'physics.json', {'max_steer_deg': [w.max_steer_angle for w in physics.wheels],
                                          'mass': physics.mass, 'drag_coefficient': physics.drag_coefficient,
                                          'tire_friction': [w.tire_friction for w in physics.wheels],
                                          'wheel_positions_cm': [[w.position.x, w.position.y, w.position.z] for w in physics.wheels]})
        if urban:
            from .urban import UrbanTraffic, apply_visibility
            traffic = UrbanTraffic(world, route_record['traffic_tracks'], actors)
        left_queue, right_queue = queue.Queue(), queue.Queue()
        if live:
            from .live import LiveFrames, follow
            stream = LiveFrames()
            callback_id = world.on_tick(lambda snap: stream.receive('snapshot', snap))
            spectator = world.get_spectator()
            follow(spectator, vehicle.get_transform())
            print(f'Live chase camera | {arm} | preparing stereo tracking', flush=True)
        left_sensor, mount = make_camera(world, vehicle, config['camera'], -1,
            (lambda image: stream.receive('left', image)) if live else left_queue.put)
        sensors.append(left_sensor)
        right_sensor, _ = make_camera(world, vehicle, config['camera'], 1,
            (lambda image: stream.receive('right', image)) if live else right_queue.put)
        sensors.append(right_sensor)
        save_json(output / 'camera_attributes.json', {'left': dict(left_sensor.attributes), 'right': dict(right_sensor.attributes)})
        for kind, target in [('collision', collision_events), ('lane_invasion', lane_events)]:
            sensor = world.spawn_actor(world.get_blueprint_library().find(f'sensor.other.{kind}'), carla.Transform(), attach_to=vehicle)
            sensor.listen(lambda event, collection=target: collection.append(event.frame))
            sensors.append(sensor)
        vehicle.apply_control(carla.VehicleControl(brake=1.0))
        def next_frame():
            if live:
                return stream.next()
            frame = world.tick()
            return world.get_snapshot(), exact_frame(left_queue, frame), exact_frame(right_queue, frame)

        for _ in range(config['warmup_ticks']):
            snapshot, left, right = next_frame()
        initial_pose = np.array(snapshot.find(vehicle.id).get_transform().get_matrix())
        save_json(output / 'initial_anchor.json', {'vehicle_pose': initial_pose.tolist(), 'left_camera_mount': mount.tolist(),
                                                  'policy': 'One starting pose only. No subsequent oracle correction, scale fitting, or map-reset reanchoring.'})
        worker = OrbWorker(settings_path, output / 'orb.log', initial_pose, mount)
        # Initialize while stationary, with the same policy in both arms.
        if live:
            snapshot, left, right = next_frame()
        initialization_start = left.timestamp
        initial_loc = worker.update(left, right)
        initialization['frames'] = 1
        for _ in range(39):
            if initial_loc['valid']:
                break
            snapshot, left, right = next_frame()
            initial_loc = worker.update(left, right)
            initialization['frames'] += 1
        initialization['success'] = bool(initial_loc['valid'])
        initialization['sim_seconds'] = left.timestamp - initialization_start
        save_json(output / 'initialization.json', initialization)
        controller = PurePursuit(route, config['controller'])
        start_time = snapshot.timestamp.elapsed_seconds
        gt_segment, max_progress, lost_time, departure_time, image_index = 0, 0., 0., 0., 0
        fields = ['frame', 'time_s', 'gt_x', 'gt_y', 'gt_yaw_rad', 'est_x', 'est_y', 'est_yaw_rad',
                  'position_error_m', 'heading_error_deg', 'cross_track_m', 'completion', 'speed_mps',
                  'steer', 'throttle', 'brake', 'tracking_state', 'map_id', 'localization_valid',
                  'map_reset', 'tracking_ms', 'roundtrip_ms', 'lane_departure', 'collision_count', 'lane_invasion_count']
        if urban:
            fields.extend(['storm_active', 'camera_obstructed'])
        if live:
            fields += ['drive_wall_s', 'pose_age_at_command_s']
        with (output / 'telemetry.csv').open('w', newline='') as handle:
            writer = csv.DictWriter(handle, fieldnames=fields)
            writer.writeheader()
            drive_started = time.monotonic()
            previous_time = start_time
            next_label = -1
            for tick in itertools.count():
                now_sim = snapshot.timestamp.elapsed_seconds
                if live:
                    dt = now_sim - previous_time if tick else snapshot.timestamp.delta_seconds
                    previous_time = now_sim
                if snapshot.frame != left.frame:
                    raise RuntimeError('Snapshot and stereo pair frame mismatch')
                state = snapshot.find(vehicle.id)
                gt = np.array(state.get_transform().get_matrix())
                v = state.get_velocity()
                speed = math.sqrt(v.x*v.x + v.y*v.y + v.z*v.z)
                occluded = 25. <= now_sim - start_time < 25. + blackout_s
                if occluded:
                    from .urban import obstructed_image
                    observed_left, observed_right = obstructed_image(left), obstructed_image(right)
                else:
                    observed_left, observed_right = left, right
                loc = initial_loc if tick == 0 else worker.drive_update(observed_left, observed_right)
                if not initialization['success']:
                    # A moving GT shadow estimator cannot receive a new oracle anchor.
                    loc['pose'], loc['valid'] = None, False
                estimated = loc['pose']
                selected_pose = gt if arm == 'ground_truth' else estimated
                if selected_pose is None:
                    command = {'steer': 0., 'throttle': 0., 'brake': 1.}
                else:
                    command = controller.command(selected_pose, speed, dt)
                progress, cte, segment = route.project(rear_position(gt, config['controller']['rear_axle_x_m']), max(0, gt_segment - 5), gt_segment + 60)
                gt_segment = max(gt_segment, segment)
                max_progress = max(progress, max_progress)
                # Conservative vehicle-width corridor proxy. Lane marking events are logged separately.
                half_lane = route_record['lane_widths'][segment] / 2
                departed = abs(cte) + vehicle.bounding_box.extent.y > half_lane
                departure_time = departure_time + dt if departed else 0.
                lost_time = 0. if loc['valid'] else lost_time + dt
                current_time = snapshot.timestamp.elapsed_seconds - start_time
                position_error = float(np.linalg.norm(estimated[:2, 3] - gt[:2, 3])) if estimated is not None else math.nan
                heading_error = math.degrees(angle_error(yaw(estimated), yaw(gt))) if estimated is not None else math.nan
                row = dict(frame=snapshot.frame, time_s=current_time, gt_x=gt[0, 3], gt_y=gt[1, 3], gt_yaw_rad=yaw(gt),
                           est_x=estimated[0, 3] if estimated is not None else math.nan,
                           est_y=estimated[1, 3] if estimated is not None else math.nan,
                           est_yaw_rad=yaw(estimated) if estimated is not None else math.nan,
                           position_error_m=position_error, heading_error_deg=heading_error, cross_track_m=cte,
                           completion=min(1., max_progress / route.arclength[-1]), speed_mps=speed,
                           tracking_state=loc['state'], map_id=loc['map_id'], localization_valid=int(loc['valid']),
                           map_reset=int(loc['map_reset']), tracking_ms=loc['tracking_ms'], roundtrip_ms=loc['roundtrip_ms'],
                           lane_departure=int(departed), collision_count=len(collision_events), lane_invasion_count=len(lane_events), **command)
                if urban:
                    row['camera_obstructed'] = int(occluded)
                    row['storm_active'] = int(storm_at is not None)
                    traffic.update(current_time)
                    if not blackout_s and urban != 'clear' and current_time >= 25 and storm_at is None:
                        apply_visibility(world, urban)
                        storm_at = current_time
                        save_json(output / 'storm.json', {'requested_at_sim_s': storm_at,
                                  'weather': weather_record(world.get_weather())})
                        print(f'{arm}: {urban} weather at {current_time:.2f}s', flush=True)
                if live:
                    follow(spectator, state.get_transform())
                    if current_time >= next_label:
                        label = 'GROUND TRUTH' if arm == 'ground_truth' else 'ORB-SLAM3'
                        location = state.get_transform().location
                        location.z += 2.1
                        world.debug.draw_string(location, label, False, carla.Color(255, 255, 255), .28, False)
                        next_label = current_time + .25
                    row['drive_wall_s'] = time.monotonic() - drive_started
                    row['pose_age_at_command_s'] = world.get_snapshot().timestamp.elapsed_seconds - now_sim
                rows.append(row)
                writer.writerow(row)
                if live and record and int(current_time * 5) >= image_index:
                    # Preserve the time axis through intervals with fewer camera samples.
                    while image_index and image_index < int(current_time * 5):
                        os.link(images / f'{image_index-1:06d}.jpg', images / f'{image_index:06d}.jpg')
                        image_index += 1
                    record_image(left, row, arm, images / f'{image_index:06d}.jpg', config['scenario']['label'])
                    image_index += 1
                if record and not live and tick % config['record_every_ticks'] == 0:
                    record_image(left, row, arm, images / f'{image_index:06d}.jpg', config['scenario']['id'])
                    image_index += 1
                if tick % 100 == 0:
                    handle.flush()
                    print(f'{arm}: {current_time:.1f}s {100*row["completion"]:.1f}% CTE={cte:+.2f} m ORB={loc["state"]} error={position_error:.2f} m', flush=True)
                reason = None
                if arm == 'orb_slam3' and not initialization['success']:
                    reason = 'initialization_failed'
                elif collision_events:
                    reason = 'collision'
                elif departure_time >= config['lane_departure_duration_s']:
                    reason = 'lane_departure'
                elif arm == 'orb_slam3' and loc['map_reset']:
                    reason = 'map_reset'
                elif arm == 'orb_slam3' and lost_time >= config['tracking_loss_timeout_s']:
                    reason = 'tracking_loss'
                elif route.arclength[-1] - max_progress < 2.0 and np.linalg.norm(rear_position(gt, config['controller']['rear_axle_x_m']) - route.points[-1, :2]) < 3.:
                    reason = 'completed'
                if not reason and current_time + 1e-6 >= config['max_sim_seconds']:
                    reason = 'timeout'
                if reason:
                    outcome = reason
                    if record:
                        record_image(left, dict(row, outcome=reason), arm, images / f'{image_index:06d}.jpg', config['scenario']['id'])
                    break
                vehicle.apply_control(carla.VehicleControl(**command))
                snapshot, left, right = next_frame()
        drive_ended = time.monotonic()
        print(f'{arm}: {outcome}', flush=True)
    finally:
        if traffic:
            save_json(output / 'traffic.json', traffic.snapshot())
        if live and actors:
            vehicle.apply_control(carla.VehicleControl(brake=1.0))
        if callback_id is not None:
            world.remove_on_tick(callback_id)
        if worker:
            worker.close()
        for sensor in sensors:
            sensor.stop()
        for actor in reversed(actors + sensors):
            actor.destroy()
        world.apply_settings(original_settings)
        summary = summarize(rows, outcome, time.monotonic() - started)
        if live and callback_id is not None:
            summary['rejected_stereo_pairs'] = stream.rejected_stereo_pairs
        if live and len(rows) > 1 and drive_ended is not None:
            wall = drive_ended - drive_started
            summary['drive_wall_s'] = wall
            summary['realtime_factor'] = summary['sim_seconds'] / wall
            summary['control_hz_wall'] = (len(rows) - 1) / wall
            summary['simulator_hz_wall'] = (rows[-1]['frame'] - rows[0]['frame']) / wall
            print(f"{arm}: {summary['realtime_factor']:.3f}x real time, "
                  f"{summary['control_hz_wall']:.1f} control updates/s", flush=True)
        if worker and worker.numeric_abort:
            summary['localizer_numeric_abort'] = worker.numeric_abort
            save_json(output / 'localizer_numeric_abort.json', worker.numeric_abort)
        summary['initialization'] = initialization
        save_json(output / 'summary.json', summary)
        if rows and record:
            encode = subprocess.run(['ffmpeg', '-hide_banner', '-loglevel', 'error', '-y', '-framerate',
                                     str(5 if live else 1 / (dt * config['record_every_ticks'])), '-i', str(images / '%06d.jpg'),
                                     '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '22', str(output / 'drive.mp4')], capture_output=True, text=True)
            if encode.returncode:
                (output / 'video-error.log').write_text(encode.stderr)
    return summary


def summarize(rows, outcome, wall_seconds):
    def stats(key, absolute=False):
        values = np.array([r[key] for r in rows], dtype=float)
        values = values[np.isfinite(values)]
        if absolute:
            values = abs(values)
        return {'mean': float(np.mean(values)), 'rmse': float(np.sqrt(np.mean(values**2))), 'p95': float(np.percentile(values, 95)),
                'max': float(np.max(values))} if len(values) else None
    return {'outcome': outcome, 'frames': len(rows), 'sim_seconds': rows[-1]['time_s'] if rows else 0.,
            'wall_seconds': wall_seconds, 'route_completion': rows[-1]['completion'] if rows else 0.,
            'cross_track_m': stats('cross_track_m', True), 'position_error_m': stats('position_error_m'),
            'heading_error_deg': stats('heading_error_deg', True),
            'speed_mps': stats('speed_mps'),
            'tracking_availability': float(np.mean([r['localization_valid'] for r in rows])) if rows else 0.,
            'tracking_ms': stats('tracking_ms'), 'roundtrip_ms': stats('roundtrip_ms'),
            'lane_invasion_events': rows[-1]['lane_invasion_count'] if rows else 0,
            'collision_events': rows[-1]['collision_count'] if rows else 0}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['probe', 'route', 'pilot', 'pair', 'live', 'summarize'])
    from .urban import CONDITIONS, OBSTRUCTIONS
    parser.add_argument('--no-video', action='store_true', help='Save telemetry and evaluation only')
    parser.add_argument('--urban', choices=CONDITIONS, help='Multi-turn route with timed oncoming traffic')
    parser.add_argument('--host')
    parser.add_argument('--port', type=int, default=2000)
    parser.add_argument('--config', type=Path, default=PROJECT / 'configs/carla_demo.json')
    parser.add_argument('--scenario', type=Path, help='Controlled weather/speed override JSON')
    parser.add_argument('--kind', choices=['demo', 'pilot', 'formal'], default='demo')
    parser.add_argument('--repetition', type=int, default=1)
    parser.add_argument('--route', type=Path, default=PROJECT / 'configs/routes/town02_demo.json')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    config = load_configuration(args.config, args.scenario)
    if args.action == 'summarize':
        manifest = json.loads((args.output / 'manifest.json').read_text())
        if manifest['config'].get('record_video') is False:
            from .analysis import write_pair_report
            write_pair_report(args.output)
        else:
            from .report import report
            report(args.output)
        return
    client, host = connect(args.host, args.port)
    if args.action == 'probe':
        print(json.dumps({'server': client.get_server_version(), 'map': client.get_world().get_map().name,
                          'maps': client.get_available_maps()}, indent=2))
        return
    if args.action == 'route':
        build_route(client, config, args.route)
        return
    if args.urban:
        if args.scenario or args.action not in ('pair', 'live', 'pilot'):
            parser.error('--urban requires a pair, live or pilot drive with the urban preset')
        config['controller']['speed_mps'] = 4.
        config['max_sim_seconds'] = 140.
        config['scenario'].update(id='urban_' + args.urban, label='Urban ' + args.urban,
                                  urban=args.urban, speed_mps=4., blackout_s=OBSTRUCTIONS.get(args.urban, 0.))
        args.route = PROJECT / 'configs/routes/town02_urban.json'
        route_record = json.loads(args.route.read_text())
        print(f"Urban route from spawn {route_record['spawn_index']}: "
              f"{route_record['length_m']:.0f} m, turns near {route_record['turn_markers_m']} m, "
              f"{len(route_record['traffic_tracks'])} oncoming vehicles", flush=True)
    else:
        route_record = json.loads(args.route.read_text())
    if route_record['map'] != config['map']:
        raise ValueError('Route and experiment map differ')
    live = args.action == 'live'
    config['record_video'] = not (args.no_video or args.urban or live)
    results_dir = 'results/live' if live else 'results/carla'
    output = args.output or PROJECT / results_dir / datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    output.mkdir(parents=True, exist_ok=False)
    save_json(output / 'manifest.json', {'created_utc': datetime.now(timezone.utc).isoformat(),
        'run_id': output.name,
        'condition_id': {'baseline': 'baseline_day', 'higher_speed': 'high_speed'}.get(config['scenario']['id'], config['scenario']['id']),
        'kind': 'live' if live else ('pilot' if args.action == 'pilot' else args.kind), 'repetition': args.repetition, 'seed': config['seed'],
        'port': args.port, 'host': host, 'carla_version': client.get_server_version(), 'config': config,
        'config_sha256': sha256(args.config), 'route_sha256': sha256(args.route), 'route': route_record,
        'scenario_sha256': sha256(args.scenario) if args.scenario else None,
        'controller_gains_sha256': controller_gains_hash(config),
        'source_sha256': {str(p.relative_to(PROJECT)): sha256(p) for p in sorted((PROJECT/'src/carla_demo').glob('*.py'))},
        'orb_stream_source_sha256': sha256(PROJECT / 'src/orb_stream.cpp'),
        'orb_stream_binary_sha256': sha256(Path(os.environ.get('CMPE249_RUNTIME_ROOT', '/opt/cmpe249')) / 'build/localization/orb_stream'),
        'dependencies': json.loads((PROJECT / 'dependencies.lock.json').read_text()),
        'scenario': dict(config['scenario'], base_weather='ClearNoon', traffic_vehicles=len(route_record.get('traffic_tracks', [])), pedestrians=0),
        'expected_weather': weather_record(build_weather(config, carla)),
        'finish_rule': 'Remaining reference arclength below 2 m and rear axle within 3 m of endpoint. Completion column retains measured route progress.',
        'design': 'Fresh world and vehicle per arm. Same fixed Pure Pursuit, route, speed target, weather, physics, camera and speedometer. Shadow ORB in GT arm. One initial SLAM pose anchor. No GT fallback.',
        'timing': 'Asynchronous variable timestep, latest matched frame; ORB nominal calibration rate 30 Hz.' if live else 'Lockstep 20 Hz simulation; measured processing time is not injected as control latency.',
        'lane_departure': 'Vehicle half-width + absolute rear-axle cross-track exceeds route lane half-width for 0.5s; corridor proxy, marking events reported separately.'})
    # Preserve the executed sources before later scenario/report code changes.
    sources = list((PROJECT / 'src/carla_demo').glob('*.py')) + [PROJECT / 'src/orb_stream.cpp']
    for source in sources:
        destination = output / 'provenance' / source.relative_to(PROJECT)
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, destination)
    for source, name in [(args.config, 'config.json'), (args.route, 'route.json'), (args.scenario, 'scenario.json')]:
        if source is not None:
            shutil.copyfile(source, output / 'provenance' / name)
    for arm in (['ground_truth'] if args.action == 'pilot' else ['ground_truth', 'orb_slam3']):
        run_trial(client, config, route_record, arm, output / arm, live=live)
    if args.action == 'pair' or (live and args.urban):
        if config['record_video']:
            from .report import report
            report(output)
        else:
            from .analysis import write_pair_report
            write_pair_report(output)
    print(f'Artifacts: {output}', flush=True)


if __name__ == '__main__':
    main()
