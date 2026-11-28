"""Ground-truth evaluation and annotation-task tooling (no PyTorch / ROS)."""
from __future__ import annotations

import json

import numpy as np
import pytest
from PIL import Image

from perception_validation.detections import normalize_names
from perception_validation.evaluate import Box, ap101, evaluate, iou_matrix, not_available, parse_label_file

NAMES = normalize_names({0: "A-BLOCK", 1: "OBSTACLE-PERSON", 2: "OBSTACLE-VEHICLE"})


def _scene(seed: int) -> Image.Image:
    rng = np.random.default_rng(seed)
    return Image.fromarray((rng.random((64, 64, 3)) * 255).astype(np.uint8)).resize((256, 256))


def test_iou():
    m = iou_matrix([Box(0, 0.5, 0.5, 0.2, 0.2)], [Box(0, 0.5, 0.5, 0.2, 0.2), Box(0, 0.6, 0.5, 0.2, 0.2)])
    assert m[0, 0] == pytest.approx(1.0) and m[0, 1] == pytest.approx(1 / 3)


def test_perfect_predictions_score_one():
    gt = {"img": [Box(0, 0.3, 0.3, 0.2, 0.2), Box(1, 0.7, 0.7, 0.1, 0.3)]}
    pred = {"img": [Box(0, 0.3, 0.3, 0.2, 0.2, 0.9), Box(1, 0.7, 0.7, 0.1, 0.3, 0.8)]}
    r = evaluate(gt, pred, NAMES)
    assert r["overall"]["mAP50"] == 1.0 and r["overall"]["mAP50_95"] == 1.0
    assert r["overall"]["@0.25"] == {"TP": 2, "FP": 0, "FN": 0, "precision": 1.0, "recall": 1.0, "F1": 1.0}
    assert r["per_class"][2]["support"] == 0 and r["per_class"][2]["AP50"] is None   # no support -> no AP


def test_missed_person_and_false_alarm_are_counted():
    gt = {"a": [Box(1, 0.5, 0.5, 0.2, 0.4)], "b": []}
    pred = {"a": [], "b": [Box(2, 0.5, 0.5, 0.3, 0.3, 0.7)]}
    r = evaluate(gt, pred, NAMES)
    person, vehicle = r["per_class"][1], r["per_class"][2]
    assert person["@0.25"]["FN"] == 1 and person["@0.25"]["recall"] == 0.0 and person["AP50"] == 0.0
    assert vehicle["@0.25"]["FP"] == 1
    cm = np.array(r["confusion_matrix"])
    assert cm[3, 1] == 1        # background row: missed person
    assert cm[2, 3] == 1        # vehicle predicted, background true: false alarm


def test_wrong_class_goes_off_diagonal_and_low_iou_is_a_miss():
    gt = {"a": [Box(0, 0.5, 0.5, 0.4, 0.4)]}
    r = evaluate(gt, {"a": [Box(1, 0.5, 0.5, 0.4, 0.4, 0.9)]}, NAMES)
    assert np.array(r["confusion_matrix"])[1, 0] == 1 and r["per_class"][0]["AP50"] == 0.0
    r = evaluate(gt, {"a": [Box(0, 0.8, 0.8, 0.1, 0.1, 0.9)]}, NAMES)
    assert r["overall"]["@0.25"]["TP"] == 0


def test_no_predictions_at_all():
    r = evaluate({"a": [Box(0, 0.5, 0.5, 0.1, 0.1)]}, {}, NAMES)
    assert r["overall"]["predictions"] == 0 and r["overall"]["mAP50"] == 0.0 and r["overall"]["@0.25"]["recall"] == 0.0


def test_ap101_known_curves():
    assert ap101(np.array([1.0]), np.array([1.0])) == pytest.approx(1.0)
    assert ap101(np.array([0.5]), np.array([1.0])) == pytest.approx(51 / 101)
    assert ap101(np.array([]), np.array([])) == 0.0


def test_label_parsing_rejects_bad_files():
    assert parse_label_file("1 0.5 0.5 0.2 0.2\n\n", 3) == [Box(1, 0.5, 0.5, 0.2, 0.2)]
    assert parse_label_file("", 3) == []                                   # verified empty image
    for bad in ("5 0.5 0.5 0.1 0.1", "0 0.5 0.5 0.1", "0 1.5 0.5 0.1 0.1"):
        with pytest.raises(ValueError):
            parse_label_file(bad, 3)


def test_not_available_never_carries_metrics():
    r = not_available("no labels")
    assert r["status"] == "NOT AVAILABLE" and "overall" not in r and "mAP50" not in json.dumps(r)


def test_annotation_task_starts_empty_and_skips_duplicates(tmp_path):
    from perception_validation.annotation_task import build
    imgs = tmp_path / "imgs"
    imgs.mkdir()
    _scene(20).save(imgs / "a.png")
    _scene(20).resize((200, 200)).save(imgs / "a_copy.png")             # near-duplicate of a.png
    _scene(21).save(imgs / "b.png")
    r = build(imgs, NAMES, tmp_path / "task")
    assert r["kept"] == ["a.png", "b.png"] and r["skipped"][0].startswith("a_copy.png")
    task = tmp_path / "task"
    assert (task / "obj.names").read_text().splitlines() == ["A-BLOCK", "OBSTACLE-PERSON", "OBSTACLE-VEHICLE"]
    assert (task / "data" / "a.txt").read_text() == ""                  # never pre-filled with predictions
    assert (task / "train.txt").read_text() == "data/a.png\ndata/b.png\n"
