# Model analysis: AutoSpeed, AutoSteer, AutoDrive

Sources: static graph inspection ([`reports/model_inspection.json`](reports/model_inspection.json)), the C++ wrappers
in `VisionPilot/modules/models/`, and offline runs ([`reports/model_validation.json`](reports/model_validation.json),
produced by [`tools/vp_model_eval.py`](tools/vp_model_eval.py) with ONNX Runtime 1.32.0 on an Apple M4).

**Method caveat.** The C++ application does not build on macOS, so pre- and post-processing were re-implemented
in Python line by line from the C++ sources. The numbers describe the models plus that replica, not a run of the
Vision Pilot binary.

## Provenance (all six files)

| File | SHA-256 (first 16) | Producer | Opset | Params | Metadata |
|---|---|---|---|---|---|
| autospeed_fp32.onnx | adff7dd9fa9c2d30 | PyTorch 2.10.0+cu128 | 18 | 9.33 M | none |
| autospeed_int8.onnx | 97e78ce4eba2228a | onnx.quantize 0.1.0 (QDQ) | 18 | 9.54 M | `onnx.infer: onnxruntime.quant` |
| autosteer_fp32.onnx | 770d26f431467bbc | PyTorch 2.11.0+cu130 | 18 | 8.22 M | none |
| autosteer_int8.onnx | 7bef4ae9cb1fadd2 | PyTorch 2.11.0+cu130 (separate export, fixed batch 1, renamed I/O) | 20 | 8.22 M | none |
| autodrive_fp32.onnx | 196a82289ba7d96f | PyTorch 2.11.0+cu130 | 18 | 10.58 M | none |
| autodrive_int8.onnx | 831ba3b3dcaaf915 | onnx.quantize 0.1.0 (QDQ) | 18 | 10.63 M | `onnx.infer: onnxruntime.quant` |

No file carries a licence, author, training-data description, version or evaluation metadata. No external data, no
custom operators. The training code and datasets live in separate repositories (`auto_speed`, `auto_steer`,
`auto_drive`) that are not part of this checkout and were not audited.

## AutoSpeed: closest-in-path object *level*, not object type

| Item | Value |
|---|---|
| Input | `input` float32 `[B, 3, 512, 1024]`, RGB, scaled to [0, 1], no ImageNet normalisation |
| Preprocessing in code | 2:1 top crop of the raw frame, resize to 1024×512 (`image_preprocessor.cpp`). The header's "letterbox" comment is wrong |
| Output | `output` `[B, 8, 10752]` = 4 box values (cx, cy, w, h in input pixels) + 4 class scores; 10752 = 128·64 + 64·32 + 32·16 anchors (YOLOv8-style, strides 8/16/32) |
| Class meaning (from `longitudinal_fusion.cpp`, `visual_interface.cpp`) | 1 = CIPO level 1 (in path, same lane), 2 = level 2 (adjacent lane, possible cut-in), 3 = level 3, 0 = other. **There is no pedestrian / vehicle / cyclist distinction** |
| Graph tail | `output = Concat(boxes·stride, Sigmoid(cls))`: class scores are **already probabilities** |
| C++ post-processing | applies a **second** sigmoid (`auto_speed.cpp:133`), threshold 0.6, NMS IoU 0.45 |
| Effect of the double sigmoid | Reported scores lie in [0.5, 0.731]; the 0.6 threshold acts as ≈ 0.405 on the true probability. Ranking is unchanged (monotonic). On 19 real VJIT photos: 1 detection as shipped, 0 with a single sigmoid |
| Distance | Not a model output. Fusion projects the box bottom-centre through the ground homography (flat-road assumption) |
| Tracking | None in the model; the longitudinal particle filter smooths distance and estimates relative velocity |
| TTC | Not computed anywhere |
| Occlusion / lighting | No evidence in this repository (no evaluation data, metrics or test sets) |

## AutoSteer: ego-path lateral positions at 64 fixed image rows

| Item | Value |
|---|---|
| Input | `input` `[B, 3, 512, 1024]`, RGB [0, 1] (int8 file: `input_0`, fixed `[1, 3, 512, 1024]`) |
| Output 1 `lane_value` / `output_xp` | `[B, 1, 64, 1]`: soft-argmax (Softmax → weighted sum / scale) = normalised horizontal position in [0, 1] at rows `linspace(0, 511, 64)` of the **cropped, resized** image |
| Output 2 `height` / `output_h_vector` | `[B, 1, 64, 1]`: `Conv → SiLU` (x·sigmoid(x)), range ≈ [−0.28, ∞). **Not a probability.** Observed maxima 1.4–9.7. The C++ treats `h ≥ 0.5` as "waypoint valid" (`lateral_fusion.cpp:188`); the training meaning is undocumented here |
| Frame of outputs | Image pixels; metric only through the ground homography H (flat road) |
| Curvature | Not output; fusion fits `y = a·x² + b·x + c` on projected points and takes the median curvature over 3–25 m |
| Junctions, sharp corners, missing markings | No evaluation evidence; a single quadratic per frame cannot represent a junction or an S-bend inside the fitted range |

## AutoDrive: two-frame end-to-end distance / presence / curvature

| Item | Value |
|---|---|
| Inputs | `image_prev`, `image_curr` `[B, 3, 512, 1024]`, BEV-warped through C, ImageNet-normalised |
| Warp C | Maps the raw camera into the Zenseact Open Dataset camera's model view, using ground points 15–150 m ahead, ±5 m lateral (`find_homography_C_matrix.py`). The model only "sees" what falls inside that band |
| Outputs | `distance` `[B,1]` from `Relu` (≥ 0, **unbounded above**); `curvature` from `Tanh` ∈ [−1, 1]; `flag_logit` |
| Decoding (C++) | distance = 150·(1 − d) m (negative if d > 1); κ = 0.21·curvature → \|κ\| ≤ 0.21 m⁻¹ (min radius ≈ 4.8 m); presence p = sigmoid(logit), used if p ≥ 0.40 |
| Temporal assumption | Two consecutive frames; the fusion assumes 10 Hz (CARLA bridge runs exactly 10 Hz). Behaviour at other frame rates is unvalidated |
| Uncertainty | None output; fusion assigns 1.5–8 m noise from p |
| Domain | Highway-oriented (D_MAX 150 m, canonical band 15–150 m) |

## Measured behaviour (Apple M4, ONNX Runtime 1.32.0)

Median single-image latency, 10 runs after 2 warm-ups, CPU provider with graph optimisation disabled (as the C++
does) and the CoreML provider:

| Model | CPU fp32 | CPU int8 | CoreML fp32 | CoreML int8 |
|---|---|---|---|---|
| AutoSpeed | 23.6 ms | 38.7 ms | 10.4 ms | **run fails** (CoreML partition error) |
| AutoSteer | 17.7 ms | 27.2 ms | 10.3 ms | 51.8 ms |
| AutoDrive | 28.7 ms | 48.1 ms | 12.7 ms | 99.2 ms |

Sequential sum (fp32, CPU) ≈ 70 ms → ≈ 14 Hz; the C++ runs the three in parallel. int8 is slower than fp32 on this
CPU and is not usable with CoreML. CUDA/TensorRT could not be tested (no NVIDIA GPU).

Behaviour on inputs:

| Input | AutoSpeed | AutoSteer (h ≥ 0.5 of 64) | Lateral fusion replica | AutoDrive (fp32) |
|---|---|---|---|---|
| Gazebo campus frame (640×480) | 0 detections (max class prob 0.004) | 13 | path **valid**, 1.7–5.4 m ahead of the bumper | d → 50.2 m, p = 0.01 (not confirmed) |
| All-black frame | 0 | 13 | path **valid** (13 inliers, CTE −0.02 m) | 19.6 m, p = 0.10 |
| Mid-grey frame | 0 | 8 | not valid | 14.0 m, p = 0.14 |
| Uniform noise | 0 | 0 | not valid | 50.1 m, p = 0.35 |
| 19 VJIT photos (scanned) | 0 (1 as shipped) | median 19 | — | — |

Key observations:
1. **A black frame yields a valid lane path.** AutoSteer reports 13 confident rows and the replicated RANSAC accepts a
   path. A failed or covered camera would therefore look like a straight road to the lateral controller.
2. **AutoDrive always outputs a distance**, also for featureless images; only the presence probability (p < 0.4 here)
   keeps it out of the fusion.
3. **int8 ≠ fp32.** AutoDrive on the campus frame: 50.2 m (fp32) vs 29.2 m (int8); curvature on a grey frame differs
   by two orders of magnitude. No calibration or accuracy report for the quantisation is included.
4. **NaN input** propagates to the AutoSteer output on the CPU provider; the C++ has no finiteness checks.
5. **Wrong input shapes** are rejected by ONNX Runtime (good); the C++ always passes the fixed shape.

## Fitness for the campus cart

* The models were trained for passenger-car viewpoints and highway distances. ADAS-SmartRYDE's camera (simulated
  640×480, ≈ 69° HFOV, 1.60 m, 8° down) maps the 15–150 m band to image rows 179–222 of 480, so AutoDrive would see
  a 43-row strip upsampled to 1024×512, and the cart's working range (0–15 m) lies outside it.
* AutoSpeed's classes describe lane relevance, not object type. The campus needs pedestrians, cyclists, barricades and
  kerbs, which the existing YOLOv8 classes and the LiDAR handle.
* None of the outputs carry calibrated uncertainty; there is no evaluation data for campus scenes; the empty-scene and
  blank-frame behaviour is unsafe for control use without an external monitor.
