# Drone Mapping

3D mapping of an indoor space with a simulated drone that uses only a stereo-depth camera and an IMU. No GPS,
magnetometer, or barometer. Split off from the racing project in this repository (branch `main`).

**Status:** the drone flies a fixed route through a warehouse and builds a colored 3D map of what it sees. It does not
choose its own route yet.

## Usage

Everything runs in one Docker container.

```sh
./dronectl rebuild  # build the image, only once
./dronectl build    # build the ROS 2 workspace
./dronectl test

./dronectl sim      # terminal 1: Gazebo + PX4 + OpenVINS, wait for "Ready for takeoff"
./dronectl map      # terminal 2: build the 3D map, start it before flying
./dronectl fly      # terminal 3: fly the route, then land
./dronectl cloud    # after stopping map: export it to runs/map/*.ply and print its accuracy

./dronectl trial map:=true    # all of it without a window, results in runs/trial
```

If the image of the racing project already exists, reuse it instead of running `rebuild`:

```sh
docker tag autonomus-drone:jazzy-px4 drone-mapping:jazzy-px4
```

| Argument | Default | For | Meaning |
|---|---|---|---|
| `world:=<name>` | `gudang` | `sim`, `fly` | `sim/worlds/<name>.sdf` with `config/world_<name>.yaml` |
| `nav:=shadow` | `vio` | `sim` | fly on GPS with VIO alongside, only for tuning VIO |
| `speed:=1.5` | `2.0` | `fly` | top speed, m/s |
| `headless:=true` | `false` | `sim`, `map` | no window |

`TRIAL_BAG=stereo ./dronectl trial` also records the stereo pair to `runs/trial/bag`, so that VIO settings can be tried
without flying (`scripts/replay_vio.sh`). `TRIAL_BAG=full` adds color and depth. `scripts/batch.sh 3 speed:=2.0` repeats a
flight and writes one line each to `runs/batch.tsv`.

## Drone

PX4's x500 with an OAK-D Lite in front. The position comes from the stereo pair and the IMU (OpenVINS); the color and
depth images are meant for the map.

| Topic | Contents |
|---|---|
| `/stereo/left`, `/stereo/right` | gray, 640 x 480 at 30 Hz, 73° wide, 7.5 cm apart |
| `/camera/image` | color, 640 x 480 at 30 Hz, 73° wide |
| `/camera/depth_image` | distance in meters (`32FC1`), 0.2-19.1 m, same pixels and time as the color image |
| `/camera/camera_info` | intrinsics |
| `/vio/odometry` | OpenVINS pose |
| `/ground_truth` | true pose from Gazebo, only for measuring errors |

The simulated depth has no noise, unlike a real OAK-D Lite.

## Map

RTAB-Map combines the depth images with the VIO pose (TF `odom` -> `base_link`) and corrects the drift when the drone sees
a place again (TF `map` -> `odom`). The correction only changes the map: PX4 keeps flying on VIO, so its position never
jumps. `scripts/map_error.py` measures the distance from each map point to the surface of the warehouse model.

A loop closure needs the same view twice, so the route ends by repeating the start of the first aisle.

## Structure

| Path | Contents |
|---|---|
| `ws/src/drone_mapping/drone_mapping/pilot.py` | takes off, follows the route, lands |
| `ws/src/drone_mapping/drone_mapping/vio_bridge.py` | PX4 IMU to OpenVINS, VIO pose back to PX4 |
| `ws/src/drone_mapping/launch/map.launch.py` | RTAB-Map and its settings |
| `ws/src/drone_mapping/drone_mapping/drone.py` | the drone model: x500 plus camera |
| `ws/src/drone_mapping/config/camera.yaml` | camera position, field of view, depth range |
| `ws/src/drone_mapping/config/world_gudang.yaml` | start position and route |
| `sim/worlds/gudang.sdf`, `sim/models/gudang/` | 30 x 20 x 8 m warehouse, exported from Blender; do not edit |
| `scripts/` | automated flight, position error, VIO replay |

- All code uses ENU coordinates. NED only appears in messages to and from PX4.
- The VIO map starts at zero where the drone starts, facing +x.
- Do not run the simulations of both projects at the same time: they use the same PX4 port (UDP 8888).

## License

MIT, see [`LICENSE`](LICENSE). The x500 and OAK-D Lite models come from
[PX4-gazebo-models](https://github.com/PX4/PX4-gazebo-models).
