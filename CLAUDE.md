# CLAUDE.md

## What this is

Imaging Lidar Place Recognition (Shan, Englot, Duarte, Ratti, Rus, "Robust Place Recognition using an Imaging
Lidar", ICRA 2021): loop-closure / place recognition for high-resolution lidars (Ouster OS1-128). Each scan is
projected to a 128x1024 intensity image; ORB features + DBoW3 bag-of-words query propose candidates, ORB/BRIEF
matching with a distance test and a PnP-RANSAC check (3D points from the cloud) validate them. Heavily adapted
from the VINS-Mono loop-closure module. ROS 1 (catkin), C++11, single node.

## Layout

- `src/loop_detection_node.cpp` - `main`: reads `config/params.yaml` (path from ROS param `lio_loop_config_file`),
  loads `config/orbvoc.dbow3` + `config/brief_pattern.yml`, subscribes `cloud_topic` (`points_raw`) and
  `path_topic` (`lio_sam/mapping/path`); publishes `loop_detector/time` (Float64MultiArray [t_cur, t_old] per
  accepted loop), `loop_detector/marker`, `loop_detector/index`, debug images.
- `src/image_handler.h` - PointCloud2 (custom `PointOuster`: x y z intensity time noise ring, row-major 128x1024)
  to range / ambient / intensity images.
- `src/keyframe.{h,cpp}` - feature extraction (ORB window/search, BRIEF via goodFeaturesToTrack), matching,
  `distributionValidation`, `PnPRANSAC`, `findConnection`.
- `src/loop_detection.{h,cpp}` - DBoW3 database, `detectLoop` (query, `min_loop_bow_th`, search gap/time).
- `src/ThirdParty/` - DUtils / DVision (BRIEF) from DBoW2.
- `config/params.yaml` - parameters (`image_crop` 256 for indoor/handheld, 0 for Jackal), `launch/run.launch`
  (node + RViz).

## Build / run (upstream)

Needs ROS 1 (Melodic: OpenCV 3, the code includes `<opencv/cv.h>` and `CV_*` C constants that OpenCV 4 / Noetic
no longer has), PCL, and DBoW3 installed from source. `catkin_make`, `roslaunch imaging_lidar_place_recognition
run.launch`, `rosbag play indoor_registered.bag -r 3`. Datasets (Indoor / Handheld / Jackal, LIO-SAM-registered
bags) are on the authors' Google Drive.

## Docker (replication)

- `Dockerfile` (`ros:melodic-perception-bionic`; all ROS/PCL/OpenCV deps are already in the base image, so no
  apt step - the image's ROS apt key is expired): DBoW3 pinned commit from source, `catkin_make -j3`, non-root
  user `demo`, default CMD `docker/run_demo.sh`. CPU only.
- `docker/fetch_indoor.sh <dir>` - downloads the paper's Indoor dataset (3.3 GB 7z, 10.8 GB bag).
- `docker/run_demo.sh` - roscore + node (upstream params with `image_crop`/`num_threads` overridable by env) +
  `loop_eval.py`, plays `$BAG` (`/points_raw`, `/lio_sam/mapping/path`) at `$RATE` (default 3, as the README), prints the summary and
  `[demo] RESULT: PASS|FAIL`. Env: `BAG`, `RATE`, `TP_RADIUS` (2 m like the paper's Indoor), `MIN_PRECISION` (0.95), `IMAGE_CROP`,
  `NUM_THREADS`, `OUT_DIR` (default a mktemp dir; `loops.csv`, `summary.txt`, `node.log`).
- `docker/loop_eval.py` - scores each `/loop_detector/time` detection: both stamps are located on the
  final LIO-SAM path (linear interpolation between poses); true positive if closer than `TP_RADIUS`.
- The node subscribes with queue size 1 and `skip_time` 0.15 s, so results depend on CPU speed and play rate.
