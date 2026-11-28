"""Class mapping, confidence handling, empty detections and serialization (no PyTorch / ROS)."""
from __future__ import annotations

import json

import pytest

from perception_validation.detections import (
    Detection,
    FrameResult,
    detections_from_arrays,
    filter_confidence,
    frames_from_json,
    frames_to_json,
    normalize_names,
    summarize,
    temporal_consistency,
)

NAMES = normalize_names({0: "A-BLOCK", 1: "OBSTACLE-PERSON", 2: "OBSTACLE-VEHICLE"})


def test_names_from_checkpoint_dict_or_list():
    assert normalize_names(["A", "B"]) == {0: "A", 1: "B"}
    assert normalize_names({"1": "B", "0": "A"}) == {0: "A", 1: "B"}       # JSON round-trip gives string keys
    with pytest.raises(ValueError):
        normalize_names({0: "A", 2: "C"})                                  # gaps are not silently accepted


def test_class_ids_map_to_checkpoint_names_and_unknown_ids_fail():
    dets = detections_from_arrays([[10, 20, 30, 60]], [0.9], [1.0], NAMES, 100, 100)
    assert dets[0].class_name == "OBSTACLE-PERSON" and dets[0].class_id == 1
    with pytest.raises(KeyError):
        detections_from_arrays([[0, 0, 1, 1]], [0.5], [7], NAMES, 10, 10)


def test_confidence_validation_and_inclusive_filter():
    dets = detections_from_arrays([[0, 0, 5, 5], [0, 0, 6, 6], [0, 0, 7, 7]], [0.25, 0.4, 0.249], [0, 1, 2], NAMES,
                                  10, 10)
    assert [d.confidence for d in dets] == [0.4, 0.25, 0.249]              # sorted by confidence
    assert [d.confidence for d in filter_confidence(dets, 0.25)] == [0.4, 0.25]
    for bad in (1.5, -0.1, float("nan")):
        with pytest.raises(ValueError):
            detections_from_arrays([[0, 0, 1, 1]], [bad], [0], NAMES, 10, 10)
    assert detections_from_arrays([[0, 0, 1, 1]], [0.1], [0], NAMES, 10, 10, min_confidence=0.2) == []


def test_boxes_are_clipped_and_normalised():
    d = detections_from_arrays([[-5, 10, 120, 50]], [0.8], [0], NAMES, 100, 200)[0]
    assert d.bbox_xyxy == (0.0, 10.0, 100.0, 50.0)
    assert d.bbox_xywhn == (0.5, 0.15, 1.0, 0.2)


def test_empty_frames_are_kept_flagged_and_counted():
    frames = [FrameResult("a.png", 0, None, 10, 10, [], {"inference": 40.0, "wall": 42.0}),
              FrameResult("b.png", 1, None, 10, 10,
                          [Detection(2, "OBSTACLE-VEHICLE", 0.65, (1, 1, 5, 5), (0.3, 0.3, 0.4, 0.4))],
                          {"inference": 50.0, "wall": 52.0})]
    s = summarize(frames, (0.25, 0.70))
    assert frames[0].empty and not frames[1].empty
    assert s["by_threshold"]["0.25"] == {"detections": 1, "empty_frames": 1, "per_class": {"OBSTACLE-VEHICLE": 1}}
    assert s["by_threshold"]["0.70"]["empty_frames"] == 2
    assert s["inference_ms"]["median"] == 45.0 and s["throughput_fps"] == round(1000 / 47.0, 2)


def test_json_round_trip_and_nan_rejected():
    det = Detection(0, "A-BLOCK", 0.5, (1.0, 2.0, 3.0, 4.0), (0.1, 0.2, 0.3, 0.4))
    frames = [FrameResult("x.jpg", 3, 0.1, 640, 480, [det], {"wall": 1.0}), FrameResult("y.jpg", 4, 0.2, 640, 480)]
    text = frames_to_json(frames, {"class_names": NAMES})
    meta, back = frames_from_json(text)
    assert back == frames and json.loads(text)["frames"][1]["empty"] is True
    assert normalize_names(meta["class_names"]) == NAMES
    with pytest.raises(ValueError):
        frames_to_json([FrameResult("z", 0, None, 1, 1, [], {"wall": float("nan")})], {})


def test_temporal_consistency_is_presence_persistence():
    def fr(i, classes):
        return FrameResult("v.mp4", i, i / 10, 10, 10,
                           [Detection(0, c, 0.9, (0, 0, 1, 1), (0.05, 0.05, 0.1, 0.1)) for c in classes])
    tc = temporal_consistency([fr(0, ["A"]), fr(1, ["A"]), fr(2, []), fr(3, ["A"])], 0.5)
    assert tc == {"A": {"frames_with_class": 3, "persistence": 0.5}}       # A->A kept once of two A->? pairs
