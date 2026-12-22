# Experiments

Each case is one simulated flight, shown in three views at 2x speed. All three passed the judge, which measures from simulator ground truth.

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
| Placement error on the blue pad | 1.0 cm | 12 cm |
| Time from hover to placed | 21.1 s | 25 s |
| Beam clearance over the hurdle | 24 cm | above 0 |
| Smallest distance between the drones | 1.18 m | 0.67 m |
| Largest beam tilt while carried | 0.2 deg | |
| Detection error at lock: eyelet 1, eyelet 2, blue pad | 1.1, 1.6, 1.8 cm | |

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
| Time from hover to placed | 22.6 s | 25 s |
| Beam clearance over the hurdle | 24 cm | above 0 |
| Smallest distance between the drones | 1.18 m | 0.67 m |
| Largest beam tilt while carried | 0.1 deg | |
| Detection error at lock: eyelet 1, eyelet 2, blue pad | 1.2, 1.0, 1.8 cm | |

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
| Placement error on the red pad | 3.2 cm | 12 cm |
| Time from hover to placed | 24.2 s | 25 s |
| Beam clearance over the hurdle | 24 cm | above 0 |
| Smallest distance between the drones | 1.18 m | 0.67 m |
| Largest beam tilt while carried | 0.2 deg | |
| Detection error at lock: eyelet 1, eyelet 2, red pad | 1.1, 1.6, 2.1 cm | |
