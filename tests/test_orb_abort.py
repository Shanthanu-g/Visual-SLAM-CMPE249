from types import SimpleNamespace
from unittest.mock import Mock
import pytest
from carla_demo.localization import OrbWorker


def failed_worker(path, message, returncode):
    path.write_text(message)
    worker = OrbWorker.__new__(OrbWorker)
    worker.log = SimpleNamespace(name=path)
    worker.update = Mock(side_effect=ConnectionError('closed'))
    worker.process = Mock()
    worker.process.wait.return_value = returncode
    worker.numeric_abort = None
    return worker


def test_confirmed_solver_abort_stays_unavailable(tmp_path):
    worker = failed_worker(tmp_path/'orb.log', 'Sophus ensure failed\nSO3::exp failed!', -6)
    image = SimpleNamespace(frame=71, timestamp=3.2)
    for _ in range(2):
        result = worker.drive_update(image, image)
        assert result['pose'] is None and not result['valid']
    assert worker.numeric_abort['frame'] == 71
    worker.update.assert_called_once()


@pytest.mark.parametrize('message,returncode', [('socket failed', -6), ('Sophus ensure failed SO3::exp failed!', -9)])
def test_other_process_errors_remain_infrastructure_failures(tmp_path, message, returncode):
    worker = failed_worker(tmp_path/'orb.log', message, returncode)
    with pytest.raises(ConnectionError):
        worker.drive_update(None, None)
