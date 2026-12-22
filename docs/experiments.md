# Experiments

The scene, the timings and the 0.80 kg drone follow the MuJoCo study in the group's report, so the two can be compared.

- [Nominal](#nominal), [beam offset](#beam-offset), [pad switch](#pad-switch): one recorded flight each
- [Test matrix](#test-matrix): 100 flights with the metrics of the report

Each recorded flight is shown in three views at 2x speed. All three passed the judge, which measures from simulator ground truth.

- **Gazebo:** the simulated scene.
- **RViz:** what the system knows, with the planned paths, the flown trails, the current phase and the target pad.
- **Perception:** the fixed camera above the scene, with the detected beam ends and pads drawn on it.

Positions are locked just before the descent and the planner uses only the locked ones, because the live detections drift once the beam is lifted or a drone or the beam covers a marker.

## Nominal

The beam starts at its normal place and the prompt names the blue pad.

```bash
ros2 launch mikasa_bringup demo.launch.xml
```

| Gazebo | RViz |
| ------ | ---- |
| ![Nominal, Gazebo](media/nominal_gazebo.gif) | ![Nominal, RViz](media/nominal_rviz.gif) |

**Perception: overhead camera**

![Nominal, overhead camera with detections](media/nominal_perception.gif)

*Yellow: beam ends (`eyelet_1`, `eyelet_2`) and pads detected now. Cyan circles: positions locked for the planner.*

| Measure | Result | Limit |
| ------- | ------ | ----- |
| Placement error on the blue pad | 1.5 cm | 12 cm |
| Time from hover to placed | 16.0 s | 25 s |
| Beam clearance over the hurdle | 11 cm | above 0 |
| Smallest distance between the drones | 0.88 m | 0.67 m |
| Largest beam tilt while carried | 0.1 deg | |
| Detection error at lock: eyelet 1, eyelet 2, blue pad | 0.1, 0.4, 1.6 cm | |

## Beam offset

The beam starts 0.2 m to the side and turned 15 degrees.

```bash
ros2 launch mikasa_bringup demo.launch.xml beam_offset_lat:=0.2 beam_yaw_deg:=15.0
```

| Gazebo | RViz |
| ------ | ---- |
| ![Beam offset, Gazebo](media/offset_gazebo.gif) | ![Beam offset, RViz](media/offset_rviz.gif) |

**Perception: overhead camera**

![Beam offset, overhead camera with detections](media/offset_perception.gif)

*Yellow: beam ends (`eyelet_1`, `eyelet_2`) and pads detected now. Cyan circles: positions locked for the planner.*

| Measure | Result | Limit |
| ------- | ------ | ----- |
| Placement error on the blue pad | 2.7 cm | 12 cm |
| Time from hover to placed | 17.2 s | 25 s |
| Beam clearance over the hurdle | 11 cm | above 0 |
| Smallest distance between the drones | 0.89 m | 0.67 m |
| Largest beam tilt while carried | 0.1 deg | |
| Detection error at lock: eyelet 1, eyelet 2, blue pad | 0.4, 0.4, 1.6 cm | |

## Pad switch

The prompt changes from the blue to the red pad 3 s into the transport.

```bash
ros2 launch mikasa_bringup demo.launch.xml pad_switch:=true
```

| Gazebo | RViz |
| ------ | ---- |
| ![Pad switch, Gazebo](media/pad_switch_gazebo.gif) | ![Pad switch, RViz](media/pad_switch_rviz.gif) |

**Perception: overhead camera**

![Pad switch, overhead camera with detections](media/pad_switch_perception.gif)

*Yellow: beam ends (`eyelet_1`, `eyelet_2`) and pads detected now. Cyan circles: positions locked for the planner.*

| Measure | Result | Limit |
| ------- | ------ | ----- |
| Placement error on the red pad | 2.6 cm | 12 cm |
| Time from hover to placed | 15.1 s | 25 s |
| Beam clearance over the hurdle | 11 cm | above 0 |
| Smallest distance between the drones | 0.88 m | 0.67 m |
| Largest beam tilt while carried | 0.1 deg | |
| Detection error at lock: eyelet 1, eyelet 2, red pad | 0.1, 0.4, 1.4 cm | |

## Test matrix

The masses, beam offsets and switch times are those of the report, listed in `src/mikasa_bringup/config/experiments/report.yaml`. The controller was tuned on the nominal flight and then left unchanged for all 100 flights. No flight was repeated or left out.

```bash
ros2 run mikasa_bringup experiments.py runs/matrix A
ros2 run mikasa_bringup experiments.py runs/matrix B
```

A run that was stopped continues where it left off. Each flight adds one row to `runs/matrix/results.csv`.

Mean ± standard deviation over the flights:

| Condition | Beam | Passed | M2 placement, cm | M3 separation, cm | M4 tilt, deg | M5 tension, % | M6 droop, cm | M7 time, s |
| --------- | ---- | ------ | ---------------- | ----------------- | ------------ | ------------- | ------------ | ---------- |
| A, standard | 0.2 kg | 20/20 | 1.30 ± 0.65 | 0.53 ± 0.27 | 0.11 ± 0.10 | 0.60 ± 0.51 | 6.52 ± 0.06 | 16.16 ± 0.33 |
| A, standard | 0.4 kg | 20/20 | 1.25 ± 0.70 | 0.55 ± 0.27 | 0.12 ± 0.10 | 2.53 ± 0.72 | 7.47 ± 0.05 | 16.19 ± 0.34 |
| A, standard | 0.6 kg | 20/20 | 1.20 ± 0.67 | 0.56 ± 0.28 | 0.12 ± 0.08 | 2.66 ± 0.57 | 8.35 ± 0.07 | 16.19 ± 0.34 |
| B, heavy beam | 0.8 kg | 10/10 | 1.23 ± 0.70 | 0.49 ± 0.30 | 0.21 ± 0.14 | 2.92 ± 0.81 | 9.22 ± 0.08 | 16.08 ± 0.34 |
| B, heavy beam | 1.0 kg | 10/10 | 1.24 ± 0.70 | 0.49 ± 0.29 | 0.16 ± 0.09 | 2.15 ± 0.51 | 10.01 ± 0.11 | 16.10 ± 0.34 |
| B, large offset | 0.4 kg | 10/10 | 1.32 ± 0.64 | 0.53 ± 0.29 | 0.08 ± 0.03 | 2.29 ± 0.68 | 7.43 ± 0.12 | 16.41 ± 0.62 |
| B, pad switch | 0.4 kg | 10/10 | 1.66 ± 0.88 | 0.43 ± 0.27 | 0.16 ± 0.11 | 2.25 ± 0.81 | 7.77 ± 0.20 | 15.14 ± 0.56 |

- **M2:** horizontal distance from the beam centre to the pad centre, 0.5 s after the release
- **M3:** RMS error of the 0.90 m between the drones while carrying
- **M4:** largest beam tilt while carrying
- **M5:** difference between the two tether tensions as a share of their sum, while carrying
- **M6:** RMS height of the drones below their setpoints while carrying. Most of it is lag behind the moving setpoint during the lift
- **M7:** time from hover to the release. The recorded flights above give the time until the judge sees the beam settled, about 0.5 s later

### Differences from the MuJoCo study

- The drones fly on ArduPilot, not on the study's own controller.
- The tether is a rigid stop at 0.45 m instead of a 700 N/m spring, and weighs 25 g per side with its hook.
- The planner slows down when the formation error grows.
- The drones retreat forward after the release and land.
- The conditions with camera noise were not flown.
- In three of the ten pad switch flights (seeds 2003, 2004 and 2008) the switch came during the lift, before the transport.
