# Dataset leakage audit (2026-11-29)

Tool: `python -m perception_validation.leakage` (SHA-256 + 64-bit pHash + dHash; mosaics split into their 4×4 tiles). Raw results: [`leakage/leakage.json`](leakage/leakage.json).

Thresholds: **near-duplicate** when pHash ≤ 10 and dHash ≤ 14 of 64 bits; **candidate** when pHash ≤ 16. Every candidate was checked visually. Boxes drawn on both sides raise the distances, so the candidate band is deliberately wide.

## Sets compared

| Set | Items | Origin |
|---|---|---|
| `pdf` | 19 | VJIT Green Campus document photos (candidate independent test set) |
| `predictions` | 14 | `runs/…/result/predict/*.jpg`: dataset images with old-model boxes |
| `val_tiles` | 48 | `train4/val_batch0-2_labels.jpg`: validation-split images (172 in total) |
| `train_tiles` | 48 | `train4/train_batch1360-1362.jpg`: training-split images, mosaic off (622 in total) |
| `video` | 25 | `output_video.mp4`, one frame per second |

## Findings

| Data | Status | Evidence |
|---|---|---|
| VJIT Green Campus photos vs. every available dataset image | **PASS** (limited) | No exact, near-duplicate or candidate match against any of the 14 prediction images, 48 validation tiles, 48 training tiles or 25 video frames. Their burned-in capture dates (30 Aug 2023, 30 Sep 2023, 28 Feb 2024) and apps (GPS Map Camera, NoteCam) differ from the dataset captures (12 Nov 2024, `20241112_*`, `VID_20241112_*`). **Limit:** only 96 of the 861 dataset images (11 %) are visible locally, so overlap with the rest cannot be excluded by hashing. Date and source evidence makes it unlikely |
| Duplicates inside the document | **WARNING** (handled) | page-1 #1 = page-7 #1 (pHash 2, dHash 2); page-2 #2 = page-9 #2 (pHash 4, dHash 6). Counted once in annotation tasks; inference statistics cover all 19 crops and say so |
| 14 prediction images | **BLOCKED** as independent validation | Roboflow export names (`.rf.<hash>`), so they belong to the dataset. **Confirmed validation-split member:** `20241112_140939_Result_png.rf.8ff3bf…jpg` = `val_batch0_labels#04` (same scene; the tile header prints `20241112_140939_Result_`; pHash 14 because of the different drawn boxes). The validation split selected `best.pt`, so it is not independent. The split of the other 13 is unknown. They also carry the old model's boxes, so they cannot be re-inferred cleanly |
| `output_video.mp4` | **BLOCKED** | Old-model boxes burned into every frame, so it is not raw input. The dataset contains frames sampled from campus walking videos of the same day (`VID_20241112_142456/145639/150020`); no frame matched within the thresholds, but same-session leakage is likely. Any future video must be split by recording session, never by adjacent frames |
| Dashboard Campus Reference images | **BLOCKED** | Re-encoded copies of the 14 prediction images |
| Validation mosaics / training mosaics | **BLOCKED** | Training-process artefacts with boxes drawn; partial views only |
| Roboflow v3 **test** split (67 images, not local) | **WARNING** | Human labels and not used for training or model selection, so it is the best available held-out set. But it comes from the same 12 Nov 2024 capture session(s) as the training data, and video frames from the same recordings may sit on both sides of the split. Metrics on it are *held-out*, not *independent real-world*. Before use, run this audit against the full export and remove test images that near-duplicate train/valid images |
| Other candidate pairs (video vs. validation tiles, validation vs. training tiles) | PASS | 6 candidates (pHash 14–16) were inspected: all are different scenes with similar composition (tree-lined roads) |

## Rules for any future real-world set

1. Keep the test set physically separate from anything used for training, validation or threshold tuning.
2. Split video by **recording session/route**, never by random or adjacent frames.
3. Re-run `perception_validation.leakage` against the full training export before reporting metrics.
4. Record capture date, device and location for every session (see `CAPTURE_PROTOCOL.md`).
