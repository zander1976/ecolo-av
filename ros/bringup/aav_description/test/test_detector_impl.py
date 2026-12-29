"""Which model the detector reads, and whether it can run here."""

from aav_description import vehicle
import pytest


def test_the_model_a_mac_and_linux_read():
    assert vehicle.detector_models('', 'darwin') == [vehicle.DETECTOR_PACKAGE,
                                                     vehicle.DETECTOR_ONNX]
    assert vehicle.detector_models('', 'linux') == [vehicle.DETECTOR_ONNX]
    assert vehicle.detector_models(' models/mine.onnx ', 'linux') == ['models/mine.onnx']
    assert vehicle.detector_models('m.mlpackage', 'darwin') == ['m.mlpackage']


@pytest.mark.parametrize('model', ['models/rf-detr-nano.engine', 'models/yolo11n.pt',
                                   'models/rf-detr-small.pth'])
def test_the_python_detectors_models_are_refused_saying_how_to_make_one(model):
    with pytest.raises(ValueError, match='export_model.py --format onnx'):
        vehicle.detector_models(model, 'linux')


def test_the_runtime_library_is_found_or_said_missing(tmp_path):
    home, root = str(tmp_path / 'home'), str(tmp_path / 'repo')
    kit = f'{home}/aav-jazzy/onnxruntime/lib/libonnxruntime.so'
    assert vehicle.onnxruntime_places(home, root)[0] == kit
    there = {kit, '/usr/lib/libonnxruntime.so'}
    assert vehicle.onnxruntime_library({}, home, root, there.__contains__) == (kit, kit)
    # ORT_DYLIB_PATH wins, and must be there.
    env = {'ORT_DYLIB_PATH': '/usr/lib/libonnxruntime.so'}
    assert vehicle.onnxruntime_library(env, home, root, there.__contains__)[0] == env[
        'ORT_DYLIB_PATH']
    path, why = vehicle.onnxruntime_library({'ORT_DYLIB_PATH': '/no'}, home, root,
                                            there.__contains__)
    assert path == '' and 'no such file' in why
    path, why = vehicle.onnxruntime_library({}, home, root, lambda p: False)
    assert path == '' and 'aav-jazzy/onnxruntime' in why


def test_the_detector_says_why_it_cannot_run():
    models = ['/r/models/rf-detr-nano.onnx']
    there = set(models).__contains__
    assert vehicle.detector_problem('linux', True, models, there) == ''
    assert 'not built' in vehicle.detector_problem('linux', False, models, there)
    assert 'missing' in vehicle.detector_problem('linux', True, models, lambda p: False)
    assert vehicle.detector_problem('linux', True, models, there, 'no ONNX Runtime') == (
        'no ONNX Runtime')
    # A Mac has ONNX Runtime linked in.
    assert vehicle.detector_problem('darwin', True, models, there, 'no ONNX Runtime') == ''
