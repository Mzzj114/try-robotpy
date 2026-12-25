# Limelight Usage Analysis Notes

Running notes from the 2027 preseason discussion.

## Current inventory and project setup

- 3x Limelight 4: `limelight-left` (10.83.26.17), `limelight-front`
  (10.83.26.18), `limelight-right` (10.83.26.19).
- 1x Limelight 3 + Google Coral USB Accelerator, used last season.
- Project currently uses all three Limelight 4s for MegaTag2 localization only
  (`subsystems/limelight.py`, `subsystems/swerve_drive.py`).
  - `Limelight` reads `botpose_orb`, publishes `robot_orientation_set`, and
    polls `hb` and `tv`.
  - No neural-network pipeline result client exists yet.

## Accelerator and hardware compatibility

- **Limelight 4 does not support Google Coral.** Its accelerator path is the
  optional internal M.2 A+E Hailo-8 / Hailo-8L module. The LL4 USB-C port is
  device-side only (flashing / USB-Ethernet), not a USB host.
- **Limelight 3 supports Coral** on its USB-A host port (5 Gbps). LimelightOS
  bundles the Coral runtime, so the archived PyCoral/libedgetpu stack does not
  need to be installed on the robot.
- Coral USB Accelerator: 4 TOPS int8 Edge TPU, TensorFlow Lite int8 models
  compiled for Edge TPU. Hardware/software are end-of-life (PyCoral and
  libedgetpu archived; Mouser lists the USB unit as EOL). It still works inside
  a Limelight running LimelightOS; keep a spare.
- **Limelight 4 without Hailo** uses CPU inference only:
  - Neural Detector: MobileNetSSD-class, ~20 FPS advertised.
  - Neural Classifier: supported on CPU (Limelight's 15-18 FPS figure is for
    LL3 variants, not separately quoted for LL4).
  - Sensor is a monochrome OV9281 global shutter (1280x800 @ 120 FPS, 640x400
    @ 240 FPS), so color-only classes are not usable.
- **Limelight 4 with Hailo-8** adds 80 FPS YOLOv8 detection and CLIP zero-shot
  classification. Hailo-8 / 8L upgrade kits listed at $135 / $95 (stock has
  been spotty).

## Neural network capabilities (LimelightOS)

Two pipeline types:

- **Neural Detector**: returns every matching object with `class`, confidence,
  bounding box center (`tx`, `ty` in degrees), area (`ta`, %), pixel coords,
  and optionally corners. Multiple detections via JSON `Detector` array or
  `rawdetections` NT array. The primary detection also appears as the normal
  target (`tv`, `tx`, `ty`, `ta`, `tdclass`).
- **Neural Classifier**: classifies the cropped whole image into one class +
  confidence (`tcclass`, `t2d[11]`; JSON `Classifier` array). Suited to
  robot-state checks ("piece in grabber?", "which type?").

Workflow:

- Up to 10 pipelines per camera, hot-swapped with the NT `pipeline` entry.
  **Only one pipeline is active at a time**, so a camera running a neural
  pipeline is not simultaneously doing AprilTag / MegaTag2.
- Confidence threshold and crop window are configurable per pipeline.
- Runtime engine is CPU / Coral / Hailo depending on hardware.
- Pretrained FRC models are published on Limelight's downloads page.
- Custom detector: label in Roboflow -> export `.tfrecord` -> Limelight Neural
  Network Trainer (free H100 sessions; 4000 steps quick test, 20000 for
  accuracy) -> output for CPU/Coral or Hailo 8/8L. For Coral upload
  `limelight_neural_detector_coral.tflite` + `labels.txt`; for CPU select the
  quantized/8-bit TFLite model and set runtime engine to `CPU`.
- Custom classifier: Teachable Machine -> export EdgeTPU for Coral or Quantized
  for CPU.

Useful NT result entries for future integration:

| Key | Meaning |
|---|---|
| `tv`, `tx`, `ty`, `ta` | Primary target valid / offsets / area |
| `tdclass`, `tcclass` | Detector / classifier class names |
| `t2d` | Includes detector class index (`[10]`) and classifier class index (`[11]`) |
| `rawdetections` | Flat array, 12 values per detection: classID, txnc, tync, ta, 4 corners (x,y) |
| `json` | Full JSON dump (enable per-pipeline in Output tab); contains `Detector` and `Classifier` arrays |
| `tl`, `cl` | Pipeline latency / capture latency (ms) |
| `hw` | [cpu_temp_c, cpu_usage, ram_usage_pct, fps] |
| `pipeline` (set) | Switch active pipeline index (0-9) |

Limitations:

- Detector returns a 2D bounding box (bearing + rough distance from area), not
  3D pose or piece orientation. Orbits/oriented boxes are not standard.
- CPU neural inference competes with AprilTag processing for CPU headroom.
- LL4 is monochrome; color-dependent models need the LL3 (color sensor) or an
  IMX462 color kit where supported.

## Game-piece detection practices from previous seasons (2023-2026)

Teams generally separate two problems:

1. **Piece on the field** -> vision for alignment / acquisition.
2. **Piece in the robot** -> almost always a beam break, current spike, color
   sensor, photo-eye, or short-range distance sensor (CANrange / TOF). Vision
   classifiers are rare for this.

Detection methods used:

- **Color thresholding / HSV contour**: default for single-color pieces. Fast
  (runs near camera frame rate, e.g. ~90 FPS vs ~14-15 FPS for 2024 note neural
  models). Used for 2024 notes (yellow), 2025 algae (teal, round), 2023
  cones/cubes. Fragile to lighting, similar-colored field elements, and pieces
  behind the source; crop/ROI and camera angle matter.
- **Neural object detector**: used for multi-class, color-ambiguous, cluttered
  or overlapping pieces. 2023 pre-trained cone/cube detector; 2024 note
  detectors (~10-13 ft range, ~14-15 FPS on Coral-class hardware); 2025
  coral/algae models (coral is white/rectangular and very hard to detect
  reliably; algae was easy); 2026 fuel models (YOLOv11, 50+ overlapping balls,
  synthetic Blender datasets, amodal boxes for partially visible balls).
- **Neural classifier**: whole-crop state/type classification; much less common
  than sensors for presence.

What teams actually achieve:

- **Rotational align / "snap to piece" (dominant teleop use)**: PID on `tx` to
  center the piece; driver keeps forward/backward control; intake sensor ends
  the assist. One 2023 team reported ~3x faster ground pickup. Distance is
  often not computed at all — driver drives forward until the piece is in.
- **Intake assist while driving**: 2024 team 2056 translated the chassis toward
  a detected note while the intake ran. In 2026, team 581 centered on fuel
  clusters but found no benefit over a practiced driver; simpler assists
  (heading aligned to travel direction, wall-intake angle snap) were kept.
- **Full "button press -> drive over and grab"**: less common; needs distance
  estimation/stepwise approach and reliable stopping. Most teams keep the
  driver in the translation loop.
- **Autonomous correction and decisions**: pre-planned paths plus vision at
  variable points — correcting centerline drift and aligning into the intake
  (2024 teams 6647, 4738, 2056), skipping a missing piece, choosing an auto lane
  from a detected 2026 fuel-cluster map (581).
- **Multi-class selection**: separate pipeline/model per piece type (cube vs
  cone, coral vs algae), switched by the operator.
- **Prototype field-state estimation**: 2025 team 4145 combined YOLO with
  AprilTags to estimate coral/algae states on reef levels.

Reality check from 2026 (REBUILT):

- Several strong teams judged game-piece automation low ROI: 7415 wrote that
  "object detection turned out not to be needed"; Orbit 1690 abandoned cluster
  alignment even for auto; 581 found cluster centering didn't beat manual
  driving.
- Common winning pattern: sensor-based possession/indexing + coarse vision
  bearing alignment + driver-controlled translation, with vision used for auto
  correction or absence checks.

## Implications for a 2027 grab game

- Decide after kickoff based on piece properties:
  - Single distinctive color/shape -> color pipeline + simple sensors is likely
    enough.
  - Multiple classes, white/ambiguous pieces, or clusters -> neural detector.
- Candidate architecture:
  - Keep the 3x Limelight 4 on MegaTag2 localization.
  - Use the spare Limelight 3 + Coral as the dedicated neural camera for
    driver-assist alignment / auto correction. Note that dedicating an LL4 to a
    neural pipeline removes that camera from MegaTag2 while active, and LL4 CPU
    detection is ~20 FPS MobileNetSSD-class.
- Build sensor-first piece presence in the mechanism.
- Start with driver-assist rotational alignment; add full auto-intake only if
  the game clearly rewards it.

## When do we need game-piece detection? (current leaning)

- Likely **will not** use Limelight for robot state (whether a piece is held /
  intaked). Prefer a mechanism sensor (beam break, current, short-range
  distance/color sensor) unless the game really demands vision classification.
- Working view: game-piece detection is not needed most of the time. Scoring
  cycles are usually anchored to fixed field landmarks (human-fed stations,
  goals, reef faces) where AprilTag localization / fixed alignment is the
  requirement, not detecting the piece itself.
- 2025 REEFSCAPE: the main coral cycle came from the human-fed coral station
  (plus preloads). Aligning to the fixed station (AprilTags) covered the
  cycle; ground coral was difficult to detect reliably (white/rectangular) and
  many teams skipped it. Game-piece detection was fringe, mainly ground algae
  or reef-state prototypes.
- 2026 REBUILT: wide, forgiving intakes plus driver practice were enough to
  collect fuel by driving through it. Detection's only plausible use was
  heading / choosing the direction with the most balls (e.g. 581's cluster map
  used for auto lane choice); 581 found teleop cluster centering no better than
  a practiced driver, and 7415 / Orbit 1690 judged game-piece automation low
  ROI and skipped it.
- Conditions that would justify adding detection in 2027:
  - Pieces are not reliably supplied at a fixed human-fed station or known
    spawn positions.
  - Multiple piece types / orientation-critical pieces require selection.
  - Pieces are scattered or clustered so choosing which one/cluster matters,
    especially if autonomous must decide.
  - The mechanism or driver view cannot see pieces, or high-speed acquisition
    needs pre-alignment.
  - Spilled / missed pieces on the field are worth collecting and have no
    fixed landmark to align to.
  - Randomized autonomous setup or opponent interaction makes fixed paths
    unreliable.
- Default plan for now: keep the 3x LL4 on MegaTag2, keep the LL3 + Coral as a
  standby neural camera, do not build robot-state vision, build mechanism
  sensors first, and reconsider only after kickoff if a condition above is met.

## Color thresholding

Limelight color pipeline flow: HSV threshold -> erosion/dilation -> contour
filtering/sorting -> best target (`tx`/`ty` offsets, `ta` area). UI supports
eyedropper/add/subtract HSV wands, hue inversion for red, crop ROI, and contour
filters (area, aspect ratio, etc.). Hue matters most; Value minimum should be
raised above 0; color pipelines run at camera rate (e.g. 90 FPS) and need no
accelerator or trained model.

### When color thresholding is a useful option

Game piece characteristics:

- **Unique, saturated hue** in the venue: target color is not shared by field
  elements, carpet, wall panels, tape/markings, alliance bumpers, robot LEDs,
  human clothing, or other game pieces. Saturated colors (yellow, teal,
  purple, orange, green) are strong; white/gray/silver/black are weak.
- **Uniform, matte, diffuse surface:** one solid color, not glossy, metallic,
  translucent/see-through, patterned, or covered in high-contrast lettering;
  color should stay stable with viewing angle and exposure.
- **Compact, consistent shape:** round ball, ring, cube, or similarly solid
  blob that contour filters (area, circularity, aspect ratio, solidity) can
  isolate. Thin/irregular/deformable pieces are harder.
- **Separated targets and enough pixels:** pieces do not overlap into one
  blob, and are large enough on the sensor at the needed range. Small/far
  pieces need tighter ROI, better camera angle, or more resolution.
- **Simple background / usable ROI:** camera can be angled/cropped so the
  piece is seen against mostly non-matching background (high-angle view helps
  see top surfaces of flat/ring pieces).

Game/task characteristics:

- Only **bearing/coarse heading/area** is needed — not class identity,
  orientation, exact distance, or count. Color gives centroid and blob size,
  not orientation or instance separation.
- Single piece type, or piece types that are strongly hue-separated
  (yellow vs purple, etc.).
- Pieces appear in a mostly predictable region (ground ahead, intake zone),
  with controllable framing.
- Lighting is reasonably stable, and exposure/gain can be fixed; plan for
  per-event/per-match HSV retuning if arena lighting changes.
- If the pieces are red, remember hue wraps around 0 (use hue inversion), and
  red/blue collides with alliance colors and markings.

### Historical examples

Good targets:

- **2024 CRESCENDO Notes** (bright yellow ring): broadly used color pipelines
  for note alignment at ~90 FPS vs ~15 FPS neural on comparable hardware;
  2056 used color note tracking with a high camera angle; 4678 added
  headlights for consistent color; teams reported ~10 ft / 3 m range. Known
  issues: false positives behind the source, tuning sensitivity, and low
  mounts seeing only the ring side.
- **2025 REEFSCAPE Algae** (teal round ball): unique teal on the field and
  always round; considered easy for color. (Some teams still needed careful
  HSV tuning to get range past ~30 in.)
- **2023 CHARGED UP Cones/Cubes** (yellow cones, purple cubes): strongly
  hue-separated; basic HSV thresholding could identify and locate them; teams
  noted ML wasn't necessary for bearing/class. Cone orientation/thin profile
  still limited what any box detector could do.
- **2020/2021 Power Cells** (yellow-green balls): classic high-contrast color
  targets on a dark/gray field.

Bad or mixed targets:

- **2025 REEFSCAPE Coral** (white rectangle): low saturation white matching
  walls, field markings, and robots; translucent/see-through portions,
  reflective/colored reflections, red/black lettering, and variable
  rectangle/parallelogram outline. Color recognition confused it with other
  white objects; even neural models struggled ("nearly impossible", mostly
  learned contiguous white pixels). ROI cropping could only partly mitigate.
- **2022 RAPID REACT Cargo** (red and blue fuzzy oversized tennis balls):
  each alliance processed its own color, but red/blue are everywhere on an
  FRC field (bumpers, alliance walls, tape/rings, LEDs) and both ball colors
  were present at once. A 2022 team ended up using neural detection plus
  red/blue OpenCV masks to disambiguate and still had false detections.
- **2026 REBUILT Fuel** (yellow balls): hue was usable, and HSV blob detection
  was fast for single balls, but dense clusters merged into single blobs;
  circle fitting/contours were not robust to distortion and oblique angles;
  teams wanting counts/positions moved to YOLO models. Also reported
  per-match/per-event HSV retuning when lighting changed drastically. Good
  for coarse "yellow blob ahead" heading, poor for counting individual balls.
- **General bad cases:** gray/silver on gray carpet, white on white
  walls/markings, translucent/reflective pieces, multicolor/patterned pieces,
  tiny/far targets, heavily overlapping clusters, and targets sharing colors
  with alliance/field/robot elements.

### Practical takeaway for 2027

- If the 2027 piece is a single, solid, saturated, unique-color object with a
  compact shape, color thresholding is the cheapest and fastest heading-assist
  option (no Coral/model needed, runs on any Limelight at camera rate).
- If it is white/gray/black, translucent, multi-colored, overlaps in piles, or
  needs class/orientation/count, plan on sensors for state and neural
  detection only if the game justifies it.
- Tuning practices: narrow Hue range, raise Value minimum, use crop ROI and
  contour filters, fix exposure/gain, consider ring light/headlights, expect
  per-venue retuning.

## Where a neural model would come from

Priority order for 2027:

1. **Limelight official pretrained game model** (Downloads page): free,
   drag-and-drop `.tflite` + `labels.txt`, published per game for Limelight
   CPU / Google Coral / Hailo 8 / Hailo 8L (e.g. 2023 Cones & Cubes, 2024
   Notes, 2025 Coral/Algae, 2026 Fuel B1). Easiest path; availability and
   quality vary by game and may lag kickoff. Must pick the file matching the
   runtime: Edge TPU-compiled Coral `.tflite` for LL3+Coral, quantized/CPU
   `.tflite` for LL4 CPU, `.hef` for Hailo.
2. **Community / other teams' models**: Roboflow Universe projects, Chief
   Delphi / Open Alliance releases (e.g. 2025 Ri3D coral/algae YOLO models,
   2024 note detector models, 2026 Wave Robotics YOLOv11 and 6238 synthetic
   Blender fuel model). Fast to try, but must be in a Limelight-compatible
   format for the target runtime; PhotonVision RKNN/YOLO `.pt` models are not
   directly usable on LimelightOS. Verify on our camera/lighting/piece.
3. **Train our own** (only if official/community models are insufficient or we
   need custom classes):
   - Detector: collect and label images in Roboflow (use camera angle,
     lighting, distances expected on robot; augment sensibly) -> export
     `.tfrecord` zip -> share via Google Drive -> Limelight Neural Network
     Trainer (`tools.limelightvision.io/neural-network-trainer`) -> choose
     platform "Limelight CPU / Google Coral" or "Hailo 8 / 8L" -> free H100
     training (4000 steps quick test, 20000 for accuracy; up to ~5 hours) ->
     download archive with model + `labels.txt`. Community examples show
     modest datasets work (60 images augmented to ~2600; <400 images for a
     reef-state prototype), and synthetic Blender datasets are an option.
   - Classifier: Teachable Machine -> Export TFLite as EdgeTPU (Coral) or
     Quantized (CPU).
   - Upload model + labels via the Limelight web UI; model is stored and run
     locally on the Limelight during matches (no cloud/internet dependency).

Costs/caveats:

- Model files are runtime-specific (Coral Edge TPU vs CPU TFLite vs Hailo
  HEF); a Coral model will not run on LL4 CPU, and LL4 cannot use Coral.
- Model is game-specific and camera/lighting-specific; expect annual retraining
  and on-robot validation. Data collection/labeling is the main hidden effort.
- Keep official models as baseline; fine-tune/replace only if detection misses
  pieces or false-positives in our venue.

## Open questions / next steps

- What will the 2027 grabber mechanism look like (single piece vs clusters,
  expected color/geometry/shape)?
- Prototype the LL3 + Coral neural pipeline with a 2025/2026 model and measure
  FPS, latency, and detection range on the practice setup?
- When needed, extend `subsystems/limelight.py` with neural result fields
  (`tv` already exists; add `rawdetections` / `json` parsing, `tdclass` /
  `tcclass`, `pipeline` switching, and latency/FPS telemetry).
- For localization debugging, always compare against the established
  `hs2ndfloor.md` map baseline: right-hand wall tags 0 & 2 at `y = -1.30175`
  facing `+Y`; back wall tag 4 at `x = -2.24155` facing `+X`.
