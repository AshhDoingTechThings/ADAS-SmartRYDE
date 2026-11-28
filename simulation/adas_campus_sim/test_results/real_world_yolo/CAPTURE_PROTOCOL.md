# Capture protocol: real-world VJIT validation footage

Goal: an **independent test set** of colour images and video that train4 has never seen, covering the conditions the cart will meet, with enough metadata to explain failures. This is a perception data collection exercise only.

## Safety and privacy (mandatory)

* **No vehicle is driven autonomously, and nothing is actuated.** Footage is captured hand-held, on a pushed trolley, or on the parked or manually driven cart with the camera recording only. No steering, throttle, brake, GPIO or ROS motion stack is involved.
* Get permission from the campus administration. Inform security. Do not film inside classrooms or private offices.
* Treat footage as **personal data**: faces and number plates appear. Store it on the team drive, **never** in the public repository. Publish only aggregate metrics, or images that have been blurred.
* Capturing does not require stepping into traffic. Hold position on footpaths; one person spots for the camera operator.

## Camera and mounting

| Item | Preferred | If different, record |
|---|---|---|
| Camera | The planned vehicle camera (Arducam IMX477, lens to be fitted) | Make/model, sensor, lens focal length |
| Resolution / frame rate | Native, at least 1920×1080, 30 fps; stills at full resolution | Actual values |
| Height | Planned mount height on the cart (≈1.6 m above ground, 8° down in `config/sensors.yaml`) | Measured height and tilt |
| Orientation | Landscape, forward-facing, level horizon | Portrait or angle |
| Settings | Auto exposure, fixed focus at infinity if possible, stabilisation off, HDR off | Any change |

A phone is acceptable for a first set if its field of view, resolution, height and angle are written down. The 2024 training videos were portrait phone recordings; landscape vehicle-camera footage is itself a domain shift and must be reported as such.

## Coverage matrix (each cell ≥ 1 session; aim for ≥ 3 sessions in total)

| Location / scene | Bright sun | Overcast | Strong shadows (trees) | Morning / evening low sun |
|---|---|---|---|---|
| A-, B-, C-, D-, E-, N-, S-BLOCK frontages | ✓ | ✓ | ✓ | ✓ |
| Canteen, engineering workshop | ✓ | ✓ | ✓ | |
| Main entry and exit gate | ✓ | ✓ | | ✓ |
| Internal roads and junctions | ✓ | ✓ | ✓ | ✓ |
| Pedestrian crossings, footpaths | ✓ | ✓ | ✓ | |
| Barricades, cones, dividers (all kerb types) | ✓ | ✓ | ✓ | |

Within each session, deliberately vary:
* **Pedestrian density:** empty, a few people, class-change crowds.
* **Vehicles:** parked and moving cars, motorcycles, scooters, bicycles, buses.
* **Distance:** the same object at about 3 m, 10 m and 25 m.
* **Occlusion:** people behind vehicles and trees, partly visible barricades.
* **Viewpoint:** straight on, oblique, approaching a junction, turning.

## Session log (one row per recording, kept with the data)

`session_id, date, start/end time, weather, location/route, device, resolution/fps, height, tilt, operator, notes (crowds, events, issues)`

GPS position (phone app or the cart's GNSS) is useful, and needed later for the surveyed map.

## Sampling and splits

* **Video:** extract frames at a fixed interval (e.g. 1 frame/s), then drop near-duplicates with `perception_validation.leakage`. Never mix frames from one recording across train and test.
* **Split by session or route.** Whole sessions go to *test*; the test set is frozen before any model is trained or tuned on new data.
* **Size target for a first meaningful test:** ≥ 300 images and ≥ 50 instances each of OBSTACLE-PERSON, OBSTACLE-VEHICLE, BARRIERS, ROADS and every DIVIDER class that is kept, from ≥ 3 sessions.
* Before reporting, run the leakage audit against the full training export (Roboflow v3) and every earlier capture.

## What is needed beyond the existing material

The historic media cannot validate the model: there are no original photos or raw video, the predictions are dataset images with boxes drawn, and the video has boxes burned in. Only these captures can give an independent test. The quickest interim step is the Roboflow v3 test split (held-out, same capture day as training; see `DATASET_LEAKAGE_AUDIT.md`).
