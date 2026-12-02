from types import SimpleNamespace

from carla_demo.live import LiveFrames


def test_latest_complete_pair_with_matching_timestamps():
    stream = LiveFrames()
    for frame in (1, 2, 3):
        for key in ('right', 'snapshot', 'left'):
            sample = SimpleNamespace(frame=frame, timestamp=frame + (0.01 if (frame, key) == (3, 'left') else 0))
            stream.receive(key, sample)
    assert [item.frame for item in stream.next()] == [2, 2, 2]
    assert stream.rejected_stereo_pairs == 1
    for key in ('right', 'left', 'snapshot'):
        stream.receive(key, SimpleNamespace(frame=4, timestamp=4))
    assert [item.frame for item in stream.next()] == [4, 4, 4]
