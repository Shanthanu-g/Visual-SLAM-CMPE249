"""Match asynchronous RGB and simulation callbacks by CARLA frame number."""
from threading import Condition
import time

import carla


class LiveFrames:
    def __init__(self):
        self.ready = Condition()
        self.buffers = {key: {} for key in ('snapshot', 'left', 'right')}
        self.last = -1
        self.rejected_stereo_pairs = 0

    def receive(self, key, sample):
        with self.ready:
            if sample.frame <= self.last:
                return
            buffer = self.buffers[key]
            buffer[sample.frame] = sample
            limit = 120 if key == 'snapshot' else 12
            while len(buffer) > limit:
                del buffer[min(buffer)]
            self.ready.notify_all()

    def next(self, timeout=10):
        deadline = time.monotonic() + timeout
        with self.ready:
            while True:
                snapshots, left, right = self.buffers.values()
                matched = snapshots.keys() & left.keys() & right.keys()
                for frame in sorted(matched, reverse=True):
                    if abs(left[frame].timestamp - right[frame].timestamp) > 1e-6:
                        del left[frame], right[frame]
                        self.rejected_stereo_pairs += 1
                        continue
                    self.last = frame
                    result = tuple(buffer[self.last] for buffer in self.buffers.values())
                    for buffer in self.buffers.values():
                        for frame in list(buffer):
                            if frame <= self.last:
                                del buffer[frame]
                    return result
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('No matching live stereo pair and world snapshot')
                self.ready.wait(remaining)


def follow(spectator, transform):
    location = transform.location - 7.5 * transform.get_forward_vector()
    location.z += 4
    spectator.set_transform(carla.Transform(location, carla.Rotation(
        pitch=-16, yaw=transform.rotation.yaw)))
