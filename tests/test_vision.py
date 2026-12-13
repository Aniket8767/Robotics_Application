"""Vision side: detection format, TF maths and filtering rules."""

import json
import math

from robotics_app.detection import (Detection, FilterConfig, check_reach, parse_detections,
                                    precheck, transform_point)
from robotics_app.vision_scene import build_frame, camera_to_parent_quaternion

CFG = FilterConfig()
# Camera 1 m above the table looking straight down (roll = 180 deg), as in settings.yaml.
CAM_T = (0.45, 0.0, 1.0)
CAM_Q = camera_to_parent_quaternion(math.pi, 0.0, 0.0)


def det(**kw):
    base = dict(obj_id="box", obj_class="box", confidence=0.95, valid=True,
                position=(0.0, 0.0, 0.97), yaw=0.0, frame_id="camera_link")
    base.update(kw)
    return Detection(**base)


def test_successful_detection_passes_all_checks():
    d = det(position=(-0.05, -0.20, 0.97))
    assert precheck(d, CFG).ok
    p = transform_point(d.position, CAM_T, CAM_Q)
    assert all(math.isclose(a, b, abs_tol=1e-9) for a, b in zip(p, (0.40, 0.20, 0.03)))
    result = check_reach(p, CFG)
    assert result.ok, result.reason


def test_low_confidence_is_rejected():
    r = precheck(det(confidence=0.35), CFG)
    assert not r.ok and "confidence" in r.reason


def test_invalid_flag_is_rejected():
    r = precheck(det(valid=False), CFG)
    assert not r.ok and "invalid" in r.reason


def test_nan_or_missing_position_is_rejected():
    assert not precheck(det(position=(float("nan"), 0.0, 1.0)), CFG).ok
    assert not precheck(det(position=None), CFG).ok


def test_object_outside_reach_is_rejected():
    r = check_reach((1.30, 0.50, 0.03), CFG)
    assert not r.ok and "out of reach" in r.reason


def test_object_too_close_to_base_is_rejected():
    r = check_reach((0.05, 0.05, 0.03), CFG)
    assert not r.ok and "too close" in r.reason


def test_object_below_table_is_rejected():
    r = check_reach((0.4, 0.0, -0.5), CFG)
    assert not r.ok and "height" in r.reason


def test_transform_identity_and_translation():
    assert transform_point((1, 2, 3), (0, 0, 0), (0, 0, 0, 1)) == (1, 2, 3)
    assert transform_point((1, 2, 3), (1, 1, 1), (0, 0, 0, 1)) == (2, 3, 4)


def test_scene_frame_round_trip():
    objects = [
        {"id": "a", "class": "box", "position_camera": [0.1, 0.2, 0.9], "confidence": 0.9, "valid": True},
        {"id": "b", "class": "box", "position_camera": [float("nan"), 0, 0], "confidence": 0.9, "valid": True},
    ]
    doc = build_frame(objects, "camera_link", stamp=1.0, noise_std=0.0, rng=None)
    parsed = parse_detections(json.dumps(doc))
    assert parsed[0].position == (0.1, 0.2, 0.9)
    assert parsed[1].valid is False and parsed[1].position is None   # NaN -> camera marks invalid


def test_malformed_json_entries_are_skipped():
    text = json.dumps({"frame_id": "camera_link",
                       "detections": [{"no_id": 1}, {"id": "x", "confidence": "bad", "valid": True}]})
    parsed = parse_detections(text)
    assert len(parsed) == 1 and parsed[0].confidence == 0.0
