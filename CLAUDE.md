# CLAUDE.md

## What this is

ROS 1 (Kinetic, catkin) packages of the SIAR sewer-inspection robot (UPO, ECHORD++
Urban Robotics Challenge). This checkout is the `kinetic` branch, which only keeps
the basic driver functionality:

- `siar_driver` – serial driver of the SIAR platform (motors, width adjustment, arm,
  battery), teleop nodes, calibration; custom msgs (`SiarStatus`, `SiarArmCommand`, ...)
- `siar_model` – `siar_model_viz` publishes RViz markers of the robot from `SiarStatus`
- `siar_arm` – arm controller action server (`armServosMove.action`) and trajectories
- `frame_dropper` – frame dropper / image splitter for low-bandwidth image transmission
- `udp_bridge` – UDP client/server bridge for teleoperation and telemetry
- `rssi_get` – Python node publishing RSSI of nVIP2400 radios
- `siar_packages` – metapackage

**The IROS 2017 paper's localization ("RGBD-based Robot Localization in Sewer
Networks", Alejo, Caballero, Merino) is NOT in this branch.** It lives in the upstream
`master` branch (and tags 1.1–1.3) under `localization_siar/`:
`amcl_sewer` (particle filter weighted by distance to the sewer-graph edges, forks and
manholes), `sewer_graph` + `simple_graph` (graph from lat/lon file, libkml),
`functions`, `manhole_detector` (Keras/Theano CNN on the upward depth camera, plus
`fake_detector.py` that replays hand labels). The visual odometry used in the paper is
a separate repo, robotics-upo/rgbd_odom.

## Build (native)

Catkin workspace with, next to this repo: robotics-upo/functions, arduimu_v3,
libelium_waspmote_gas_node (see README); add `localization_siar/` from the master
branch for the localization. Needs libkml-dev, libgsl-dev, pcl_ros, octomap_ros.
`catkin_make`.

## Run

Driver: `roslaunch siar_driver start.launch` (needs the robot on a serial port).
Localization experiments (master): `roslaunch amcl_sewer amcl_experiment_1.launch
bag_file:=...` (needs the 12.6 GB / 7.4 GB bags, rgbd_odom, the CNN, rviz).

## Docker (replication)

- `Dockerfile` (ros:kinetic-ros-base-xenial): fixes the expired ROS apt key, pulls the
  external deps and `localization_siar/` from master @741c98f, builds everything (-j3).
- `docker/fetch_bag_subset.py` (host, python3 stdlib): extracts `/odom` (every 5th msg)
  and the headers of `/up/rgb/image_raw/compressed` from the 12.6 GB Experiment-1 bag
  using HTTP multi-range requests on the rosbag index (~20 MB transferred instead of 12.6 GB).
- `docker/make_bag.py`: pickle -> small rosbag, adds odom->base_link TF from /odom.
- `docker/amcl_experiment_1_headless.launch`: paper's amcl_node parameters, wheel
  odometry instead of rgbd_odom, `fake_detector.py` with hand labels (`_v2`) instead of
  the CNN, ground-truth label player, no rviz.
- `docker/eval_localization.py`: error of the particle mean vs. the ground-truth manhole
  positions (`input_vector_2017-01-17-10_ground_truth`), plus odometry-only baseline.
- `docker/run_demo.sh` (default CMD): builds the bag, runs everything, prints per-manhole
  errors and `[demo] RESULT: PASS|FAIL` (mean AMCL error < MAX_MEAN_ERR=3 m).

See the Dockerfile header for the exact commands (ROS master on port 11470).
