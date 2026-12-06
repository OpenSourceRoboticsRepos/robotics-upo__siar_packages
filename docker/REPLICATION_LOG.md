---
venue: IROS
year: 2017
repo: robotics-upo__siar_packages
url: https://github.com/robotics-upo/siar_packages
commit: 2b9b3e7
paper: RGBD-based robot localization in sewer networks
languages: C++, Python
ros: ROS 1 Kinetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/fetch_bag_subset.py, docker/make_bag.py, docker/amcl_experiment_1_headless.launch, docker/eval_localization.py, docker/run_demo.sh
base_image: ros:kinetic-ros-base-xenial
gpu_required: "no"
data: "downloaded subset of the public Experiment-1 bag (12.6 GB) via HTTP range requests: /odom + /up camera image headers, ~18 MB pickle (~70 MB transferred incl. index)"
demo: amcl_sewer (paper's sewer-graph particle filter, master branch) replayed on Experiment 1 (1956 s) with wheel odometry + hand-labelled manhole detections; error vs ground-truth manhole positions
run_command: python3 docker/fetch_bag_subset.py https://robotics.upo.es/~daletei/SIAR/Dataset/2017-01-17_sewers_jan/siar_2017-01-17-10-25-40.bag /tmp/siar_data/exp1.pkl 945 1e9 5 && docker build -t osrr/robotics-upo__siar_packages:demo . && docker run --rm --name osrr_siar -e ROS_MASTER_URI=http://localhost:11470 -v /tmp/siar_data:/data osrr/robotics-upo__siar_packages:demo
result: partial
result_detail: "Exp.1 full run, 12 manhole passages: amcl_sewer error mean 0.49 m / median 0.30 m / max 1.82 m vs odometry-only mean 43 m; RGB-D odometry and CNN manhole detector replaced by wheel odom and hand labels"
fixes: localization code only in upstream master branch (fetched @741c98f); expired ROS Kinetic apt key; missing deps arduimu_v3, libelium_waspmote_gas_node, robotics-upo/functions (newer copy replaces bundled localization_siar/functions); OpenCV3 imgcodecs include in manhole_detector; sewer_graph_2 referenced by launch never committed -> test/sewer_graph; 12.6 GB bag -> HTTP multi-range extraction of /odom and image headers; odom->base_link TF synthesized from /odom
image_size: 2.19 GB
build_minutes: 5
work_minutes: 55
date: "2026-12-06"
---

## Summary

The checked-out `kinetic` branch of siar_packages only contains the SIAR robot driver
packages (driver, model viz, arm, frame dropper, UDP bridge, RSSI); the paper's
localization system lives in the upstream **master** branch (`localization_siar/`:
`amcl_sewer`, `sewer_graph`, `simple_graph`, `functions`, `manhole_detector`; also tags
1.1–1.3). The Docker image builds both (ROS Kinetic) and runs the paper's sewer-graph
AMCL on the whole Experiment 1 of the paper, using a ~18 MB subset extracted over HTTP
from the public 12.6 GB bag. Over the 12 hand-labelled manhole passages the particle
filter's mean position error is 0.49 m (median 0.30 m, max 1.82 m), versus 43 m mean
for odometry-only dead reckoning. Logged **partial** because the paper's RGB-D front-end
was substituted: wheel odometry instead of rgbd_odom (separate repo, needs the full
RGB-D streams), and the hand-labelled detector (`fake_detector.py`, labels `_v2`)
instead of the Keras/Theano CNN on upward depth images.

## Repository

- Branch `kinetic` (HEAD 2b9b3e7, shallow): frame_dropper, rssi_get, siar_arm, siar_driver,
  siar_model, siar_packages, udp_bridge. No localization code; the top README points to a
  `localization_siar` subdirectory that only exists on `master` (741c98f, Feb 2018).
- `localization_siar/README.md` (master) gives the bags: Experiment 1
  `siar_2017-01-17-10-25-40.bag` (12.6 GB), Experiment 2 `siar_2017-01-17-11-17-28.bag`
  (7.4 GB), on robotics.upo.es (still online, ~225 KB/s).
- Paper launch `amcl_experiment_1.launch`: rosbag from 950 s, rgbd_odom (front camera +
  IMU), CNN detector on /up depth, `fake_detector.py` for ground-truth labels, amcl_node,
  rviz. amcl_node consumes only the odom->base_link TF and a Bool /manhole topic.

## Steps

1. Read the repo: no localization code in this branch. `git ls-remote` + a bare clone in the
   scratch dir showed `localization_siar/` on master, demo_march_2017, alert_qt and tags
   1.1–1.3. Used master (the version whose README cites the IROS paper).
2. Data: Experiment 1 bag is 12.6 GB, server bandwidth ~225 KB/s (~16 h). The bag is
   rosbag v2.0 with **uncompressed** chunks, so `docker/fetch_bag_subset.py` reads the bag
   header and index (8 MB tail), then the per-chunk IndexData records (60 MB for the 10114
   chunks after 945 s) and finally only the needed message byte ranges (HTTP multi-range,
   150 ranges/request, 6 threads): every 5th `/odom` (~10 Hz, 19974 msgs) and the first
   110 bytes (std_msgs/Header) of each `/up/rgb/image_raw/compressed` (18906 msgs). Took
   ~5 min; output 18 MB pickle.
3. Dockerfile on `ros:kinetic-ros-base-xenial`: expired ROS key refreshed (same recipe as other
   Kinetic replications). Build errors and fixes:
   - `generate_dataset_learning.cpp: 'imdecode' is not a member of 'cv'` -> add
     `#include <opencv2/imgcodecs.hpp>` (OpenCV 3).
   - `udp_server.hpp: libelium_waspmote_gas_node/GasMeasure.h: No such file` -> clone
     libelium_waspmote_gas_node (listed in README).
   - `siar_manager_width_adjustment.hpp: functions/linear_interpolator.hpp: No such file` ->
     use robotics-upo/functions (newer superset) and drop the older bundled
     `localization_siar/functions` (same package name).
   Then all packages (incl. siar_driver, siar_model, amcl_sewer, sewer_graph) built, -j3.
4. Demo: `make_bag.py` writes /odom, a synthesized `/tf` odom->base_link (the recorded bag
   has no odom TF; the paper produced it with rgbd_odom), and header-only CompressedImages
   that drive the repo's `fake_detector.py` (detection labels `input_vector_2017-01-17-10_v2`,
   ground-truth labels `..._ground_truth` remapped to `ground_truth`). amcl_node uses the
   paper's launch parameters (400–500 particles, edgeDev 0.6, manholeDev 0.6, forkDev 1.2,
   initial pose 3,3,0.73); `sewer_graph_2` referenced by the launch was never committed,
   used `sewer_graph/test/sewer_graph`. `eval_localization.py` compares the particle mean
   at each ground-truth manhole instant with the manhole coordinates in the ground-truth
   file, plus an odometry-only dead-reckoning baseline from the same initial pose. The bag
   is played 4 s at real time (so amcl_node takes its initial odom TF) and then at 4x.
5. 400 s smoke run: 1 manhole, 0.27 m. Full run (1956 s of data, 8.5 min wall): below.

## Result

```
make_bag: wrote 38880 messages (1956.1 s) to /tmp/siar_out/exp1_subset.bag
[demo] amcl_node: 709 odometry updates, 35 manhole-weighted updates, 103 fork-weighted updates
[demo] per-manhole results (row id gt_x gt_y amcl_x amcl_y amcl_err odom_x odom_y odom_err):
0	1	21.55	21.00	21.32	20.83	0.29	21.20	19.67	1.38
1	2	68.82	65.44	66.99	65.36	1.82	66.70	65.02	2.16
2	3	70.32	87.67	70.42	87.38	0.30	74.81	86.63	4.61
3	4	48.20	109.37	47.88	109.31	0.33	52.86	104.64	6.64
4	5	21.57	131.07	22.16	130.56	0.78	17.61	112.95	18.55
5	6	5.85	116.89	6.06	116.85	0.22	14.50	91.74	26.60
6	7	-6.43	104.00	-5.56	104.45	0.98	15.85	76.01	35.77
7	8	-5.68	95.67	-5.86	95.89	0.29	21.96	68.93	38.46
8	9	12.28	77.89	12.29	78.19	0.30	46.49	75.03	34.33
9	10	36.95	52.85	37.04	53.27	0.42	73.05	95.91	56.19
10	1	21.55	21.00	21.55	20.97	0.03	113.01	99.58	120.58
11	0	0.00	0.00	0.05	0.09	0.10	143.07	93.75	171.05
[demo] manholes evaluated: 12
[demo] AMCL-sewer error: mean 0.49 m, median 0.30 m, max 1.82 m
[demo] odometry-only error: mean 43.03 m, median 30.46 m, max 171.05 m
[demo] RESULT: PASS
```

amcl_node also wrote its own paper-format stats file (`stats_experiment_1.txt`: estimate,
std-devs, lat/lon of closest manhole) to the output dir.

## How to reproduce

```
mkdir -p /tmp/siar_data
python3 docker/fetch_bag_subset.py \
  https://robotics.upo.es/~daletei/SIAR/Dataset/2017-01-17_sewers_jan/siar_2017-01-17-10-25-40.bag \
  /tmp/siar_data/exp1.pkl 945 1e9 5          # ~5 min, ~70 MB transferred
docker build --progress=plain -t osrr/robotics-upo__siar_packages:demo .
docker run --rm --name osrr_siar -e ROS_MASTER_URI=http://localhost:11470 \
  -v /tmp/siar_data:/data osrr/robotics-upo__siar_packages:demo
# options: -e RATE=4 (playback), -e DURATION=400 (first part only), -v <dir>:/tmp/siar_out (logs/bag/stats)
```

## Limitations / notes

- Not the full RGB-D pipeline of the paper: odometry is the robot's recorded wheel odometry
  (rgbd_odom, robotics-upo/rgbd_odom with cvsba, would need the full front RGB-D streams,
  i.e. most of the 12.6 GB), and manhole detection replays the authors' hand labels
  (`_v2`) rather than the CNN (`model.10-0.9861-0.9578.hdf5`, Keras+Theano, needs the /up
  depth images; ~0.5 GB+ to range-fetch at 225 KB/s, not attempted). Results are therefore
  an upper bound of the detector side and not directly comparable to the paper's numbers.
- The error metric (particle mean vs labelled manhole coordinates at labelled instants) is
  our own evaluator; the repo's stats file instead logs the closest manhole to the estimate.
- Single run (particle filter is stochastic); Experiment 2 not run (same script works with
  the other bag URL, start 390 s, `_11` label files and edited launch args).
- The driver packages (siar_driver, siar_arm, udp_bridge, ...) build but need the physical
  robot (serial port) to run; they were only compiled.
- GPU not used (none needed). Data/fetch logs in /data/ecervera/replication_scratch/robotics-upo__siar_packages.
