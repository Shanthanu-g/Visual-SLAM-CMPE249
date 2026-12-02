"""Image-only live localization, with one declared starting-pose anchor."""
from pathlib import Path
import os
import socket
import struct
import subprocess
import time
import numpy as np
from .geometry import InitialPoseAnchor

HEADER = struct.Struct('<4sQdIII')
RESPONSE = struct.Struct('<4sQiQd16f')


def receive_exact(sock, count):
    chunks = bytearray()
    while len(chunks) < count:
        block = sock.recv(count - len(chunks))
        if not block:
            raise ConnectionError('ORB-SLAM3 worker closed its socket')
        chunks.extend(block)
    return bytes(chunks)


class OrbWorker:
    def __init__(self, settings, log_path, initial_pose, mount):
        runtime = Path(os.environ.get('CMPE249_RUNTIME_ROOT', '/opt/cmpe249'))
        self.socket, child = socket.socketpair()
        self.socket.settimeout(120)
        self.log = Path(log_path).open('w')
        try:
            self.process = subprocess.Popen([str(runtime / 'build/localization/orb_stream'),
                str(runtime / 'third_party/ORB_SLAM3/Vocabulary/ORBvoc.txt'), str(settings), str(child.fileno())],
                pass_fds=(child.fileno(),), stdin=subprocess.DEVNULL, stdout=self.log, stderr=subprocess.STDOUT)
        except BaseException:
            self.socket.close()
            self.log.close()
            raise
        finally:
            child.close()
        try:
            if receive_exact(self.socket, 4) != b'RDY!':
                raise RuntimeError('ORB-SLAM3 worker did not initialize')
        except BaseException:
            self.close()
            raise
        self.socket.settimeout(30)
        self.anchor = InitialPoseAnchor(initial_pose, mount)
        self.first_map = None
        self.numeric_abort = None

    def update(self, left, right):
        if left.frame != right.frame or abs(left.timestamp - right.timestamp) > 1e-6:
            raise ValueError('Stereo pair is not synchronized')
        started = time.perf_counter()
        self.socket.sendall(HEADER.pack(b'SLAM', left.frame, left.timestamp, left.width, left.height, 4))
        self.socket.sendall(left.raw_data)
        self.socket.sendall(right.raw_data)
        magic, frame, state, map_id, tracking_ms, *values = RESPONSE.unpack(receive_exact(self.socket, RESPONSE.size))
        if magic != b'POSE' or frame != left.frame:
            raise ValueError('Invalid or mismatched localization response')
        matrix = np.array(values).reshape(4, 4)
        valid = state == 2 and np.isfinite(matrix).all()
        if valid and self.first_map is None:
            self.first_map = map_id
        reset = self.first_map is not None and map_id != self.first_map
        pose = self.anchor.convert(matrix) if valid and not reset else None
        return {'pose': pose, 'valid': bool(valid and not reset), 'state': state, 'map_id': map_id,
                'map_reset': reset, 'tracking_ms': tracking_ms,
                'roundtrip_ms': 1000 * (time.perf_counter() - started)}

    def drive_update(self, left, right):
        if self.numeric_abort is None:
            try:
                return self.update(left, right)
            except ConnectionError:
                # Only classify a confirmed native solver abort as an estimator failure.
                # Protocol, networking, OOM and other process errors still fail the trial.
                log = Path(self.log.name).read_text(errors='replace')
                if 'SO3::exp failed!' not in log or 'Sophus ensure failed' not in log:
                    raise
                code = self.process.wait(timeout=5)
                if code != -6:
                    raise
                self.numeric_abort = dict(frame=left.frame, sensor_timestamp=left.timestamp,
                    returncode=code, diagnostic='Sophus SO3 exponential failed; SIGABRT',
                    state_policy='-1 denotes no estimator response after native abort')
        return dict(pose=None, valid=False, state=-1, map_id=-1, map_reset=False,
                    tracking_ms=float('nan'), roundtrip_ms=float('nan'))

    def close(self):
        try:
            self.socket.sendall(b'STOP')
        except OSError:
            pass
        self.socket.close()
        try:
            self.process.wait(timeout=30)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        self.log.close()
