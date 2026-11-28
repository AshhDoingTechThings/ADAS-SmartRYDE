/**
 * Historical real-world reference material from the 2024 ADAS-Campus_Cruise project
 * (VJIT campus, 12 Nov 2024). The images are Roboflow 640×640 exports with the boxes of the
 * team's train4 YOLOv8n model drawn into them at that time. They are not live data, not
 * simulation output and contain no geometry (no GPS, no scale), so they cannot be used to
 * build a campus map. Files: public/campus-reference/ (re-encoded, metadata stripped).
 */

export interface ReferenceImage {
  file: string;
  kind: "photo" | "video frame";
  /** Capture time from the original file name (local time, 12 Nov 2024). */
  time: string;
  /** What is visibly in the picture (signs are quoted only as far as they are readable). */
  subject: string;
  /** Box labels drawn by the historic model, transcribed from the image (predictions, not ground truth). */
  labels: string;
}

export const REFERENCE_BASE = "/campus-reference/";

export const REFERENCE_IMAGES: readonly ReferenceImage[] = [
  { file: "01_photo_1409.jpg", kind: "photo", time: "14:09", subject: "White block with blue and ochre bands, students on the road", labels: "A-BLOCK 0.98 · OBSTACLE-PERSON, several (0.39–0.75) · ROADS 0.86" },
  { file: "02_photo_1413.jpg", kind: "photo", time: "14:13", subject: "Multi-storey white block, hedge and black-and-yellow kerb", labels: "B-BLOCK 0.94 · ROADS 0.94" },
  { file: "03_photo_1416.jpg", kind: "photo", time: "14:16", subject: "Tree-lined road with a painted black-and-yellow kerb", labels: "ROADS 0.95 · DIVIDER 0.95" },
  { file: "04_photo_1423.jpg", kind: "photo", time: "14:23", subject: "Road beside a colonnaded white block, kerbed lawn on the left", labels: "ROADS 0.99 · E-BLOCK 0.93 · DIVIDER-3 0.67 · OBSTACLE-PERSON 0.56" },
  { file: "05_photo_1449.jpg", kind: "photo", time: "14:49", subject: "Blue-and-ochre block with department signage (partly legible), lawn and kerbed path", labels: "ROADS 0.97 · N-BLOCK 0.95 · DIVIDER-3 0.87" },
  { file: "06_photo_1454.jpg", kind: "photo", time: "14:54", subject: "White block with blue pillars and a parked car", labels: "ROADS 0.86 · OBSTACLE-VEHICLE 0.68 · B-BLOCK 0.34" },
  { file: "07_photo_1456a.jpg", kind: "photo", time: "14:56", subject: "Students on the road beside a block with an \u201cARTIFICIAL INTELLIGEN\u2026\u201d sign", labels: "ROADS 0.97 · DIVIDER-3 0.74" },
  { file: "08_photo_1456b.jpg", kind: "photo", time: "14:56", subject: "Road towards a low white building and trees", labels: "ROADS 0.98 · CANTEEN 0.60 · DIVIDER-3 0.51 · B-BLOCK 0.32" },
  { file: "09_photo_1501.jpg", kind: "photo", time: "15:01", subject: "Entrance with an \u201cENGINEERING WORKSHOP\u201d sign", labels: "ROADS 0.94 · B-BLOCK 0.89 · DIVIDER 0.33" },
  { file: "10_video_1424.jpg", kind: "video frame", time: "14:24", subject: "Kerbed road beside a white block", labels: "E-BLOCK 0.98 · CC-ROAD 0.95 · OBSTACLE-VEHICLE 0.89 · DIVIDER 0.85" },
  { file: "11_video_1456a.jpg", kind: "video frame", time: "14:56", subject: "Building lobby with stairs and notice boards (\u201c\u2026TRATIVE BLOCK\u201d sign)", labels: "C-BLOCK-PATH 0.95 · C-BLOCK 0.77 · OBSTACLE-PERSON 0.75" },
  { file: "12_video_1456b.jpg", kind: "video frame", time: "14:56", subject: "Students walking on the road beside a blue-and-ochre block", labels: "OBSTACLE-PERSON 0.95, 0.91 · ROADS 0.91 · DIVIDER-3 0.72 · B-BLOCK 0.41" },
  { file: "13_video_1500.jpg", kind: "video frame", time: "15:00", subject: "\u201cV.J.I.T COLLEGE CANTEEN\u201d shop front with parked scooters", labels: "OBSTACLE-VEHICLE 0.97 · CANTEEN 0.96 · ROADS 0.92 · DIVIDER-3 0.80" },
  { file: "14_predict3.jpg", kind: "photo", time: "\u2014", subject: "Blue-and-ochre block with a covered entrance", labels: "ROADS 0.95 · C-BLOCK 0.80" },
];

/** train4 (the checkpoint used by the simulator, assets/yolo/campus_yolov8n_train4_best.pt). */
export const TRAIN4_METRICS = {
  model: "YOLOv8n (from yolov8n.pt)",
  classes: 21,
  epochs: 50,
  imgsz: 640,
  batch: 16,
  bestEpoch: 49,
  precision: 0.590,
  recall: 0.644,
  mAP50: 0.619,
  mAP50_95: 0.483,
  dataset: "Roboflow “ADAS campus_cruise” v3: 622 train / 172 val / 67 test images (CC BY 4.0)",
} as const;

export const TRAIN4_PLOTS = [
  { file: "train4_pr_curve.png", title: "Precision–recall curve (validation split)" },
  { file: "train4_confusion_matrix_normalized.png", title: "Normalised confusion matrix (validation split)" },
] as const;
