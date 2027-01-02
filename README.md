<a id="readme-top"></a>

<!-- PROJECT SHIELDS -->
[![Contributors][contributors-shield]][contributors-url]
[![Forks][forks-shield]][forks-url]
[![Stargazers][stars-shield]][stars-url]
[![Issues][issues-shield]][issues-url]
[![MIT License][license-shield]][license-url]



<!-- PROJECT LOGO -->
<br />
<div align="center">
  <a href="https://github.com/AbdillahHamzahAli/otonomus-drone-mapping">
    <img src="images/logo.png" alt="Logo: a quadcopter above a map made of green blocks" width="80" height="80">
  </a>

<h3 align="center">Autonomous Drone Mapping</h3>

  <p align="center">
    A simulated drone that explores a warehouse and builds a colored 3D map of it, using only a stereo-depth camera and an IMU.
    <br />
    <a href="#usage"><strong>Explore the docs »</strong></a>
    <br />
    <br />
    <a href="#about-the-project">View Map</a>
    &middot;
    <a href="https://github.com/AbdillahHamzahAli/otonomus-drone-mapping/issues/new?labels=bug&template=bug-report---.md">Report Bug</a>
    &middot;
    <a href="https://github.com/AbdillahHamzahAli/otonomus-drone-mapping/issues/new?labels=enhancement&template=feature-request---.md">Request Feature</a>
  </p>
</div>



<!-- TABLE OF CONTENTS -->
<details>
  <summary>Table of Contents</summary>
  <ol>
    <li>
      <a href="#about-the-project">About The Project</a>
      <ul>
        <li><a href="#how-it-works">How It Works</a></li>
        <li><a href="#the-drone">The Drone</a></li>
        <li><a href="#results">Results</a></li>
        <li><a href="#built-with">Built With</a></li>
      </ul>
    </li>
    <li>
      <a href="#getting-started">Getting Started</a>
      <ul>
        <li><a href="#prerequisites">Prerequisites</a></li>
        <li><a href="#installation">Installation</a></li>
      </ul>
    </li>
    <li>
      <a href="#usage">Usage</a>
      <ul>
        <li><a href="#exploring">Exploring</a></li>
        <li><a href="#fixed-route">Fixed Route</a></li>
        <li><a href="#exporting-the-map">Exporting the Map</a></li>
        <li><a href="#automated-trials">Automated Trials</a></li>
        <li><a href="#topics">Topics</a></li>
        <li><a href="#project-structure">Project Structure</a></li>
        <li><a href="#technical-notes">Technical Notes</a></li>
      </ul>
    </li>
    <li><a href="#roadmap">Roadmap</a></li>
    <li><a href="#contributing">Contributing</a></li>
    <li><a href="#license">License</a></li>
    <li><a href="#contact">Contact</a></li>
    <li><a href="#acknowledgments">Acknowledgments</a></li>
  </ol>
</details>



<!-- ABOUT THE PROJECT -->
## About The Project

![The 3D map of the warehouse: three racks with blue, green, and white crates, loose stacks of crates, and two walls][map]

_The map from one exploration flight of 7.5 minutes. The roof and the two nearest walls are cut away in this picture. White
areas on the floor were not seen._

The drone starts in a 30 × 20 × 8 m warehouse that it knows nothing about. It looks around, flies to the place that shows the
most new space, and repeats this. It has **no GPS, magnetometer, or barometer**: its position comes from a stereo camera
and an IMU. It can also fly a [fixed route](#fixed-route).

In the last four full explorations the drone visited 50 to 58 places in 6 to 12 minutes, flew back, and landed, see
[Results](#results).

<p align="right">(<a href="#readme-top">back to top</a>)</p>



### How It Works

![Data flow: Gazebo sends stereo images to OpenVINS, depth to the explorer, and color and depth to RTAB-Map. OpenVINS combines the images with the IMU and sends the drone pose to PX4, the explorer, and RTAB-Map. RTAB-Map sends the corrected poses of old places to the explorer. The explorer sends a path to the pilot, the pilot sends setpoints to PX4, and PX4 drives the motors in Gazebo.][how-it-works]

- **Own position** comes from [OpenVINS](https://github.com/rpng/open_vins), which combines the stereo images with the IMU.
  It slowly drifts.
- **The map** comes from [RTAB-Map](https://github.com/introlab/rtabmap). When the drone sees a place again, RTAB-Map corrects
  the drift in the map and tells `explorer`. PX4 never receives this correction, so the position it flies on does not jump.
- **The next view** comes from `explorer`, which keeps its own grid of unknown, free, and occupied cells, see
  [Exploring](#exploring).
- **The errors** are measured after the flight with the true position from Gazebo, which the flight system never sees.

### The Drone

PX4's x500 with an OAK-D Lite in front.

| | |
|---|---|
| Stereo pair | gray, 640 × 480 at 30 Hz, 73° wide, 7.5 cm apart, for the position |
| Color and depth | 640 × 480 at 30 Hz, 73° wide, depth from 0.2 to 19.1 m, for the map |
| IMU | the simulated one in PX4 |

The simulated depth has no noise, unlike a real OAK-D Lite, so a real map would be less accurate.

### Results

Four full explorations in a row with the current version, on 2 January 2027. In all four the drone finished, flew back, and
landed:

| Flight | Top speed | Exploring | Distance | Largest position error | Median map error | Without correction | Map points within 10 cm | Smallest gap to an obstacle |
|---|---|---|---|---|---|---|---|---|
| 1 | 2 m/s | 412 s | 263 m | 0.39 m | 2.8 cm | 3.7 cm | 98% | 0.28 m |
| 2 | 2 m/s | 371 s | 256 m | 0.79 m | 3.9 cm | 6.3 cm | 83% | 0.29 m |
| 3 | 2 m/s | 415 s | 259 m | 0.50 m | 4.1 cm | 10 cm | 91% | 0.23 m |
| 4 | 1 m/s | 728 s | 323 m | 1.49 m | 5.6 cm | 8.4 cm | 70% | 0.26 m |

The map error is the distance from a map point to the nearest surface of the warehouse model. The flights mapped 43 to 46%
of the surface of that model, which also counts faces that no camera can see, such as the outside of the walls. The gap is
measured from the propeller tips with the true position.

![The map from above, colored by its error. Without the correction many racks and crates are 30 cm or more off, with it nearly all are close to 0 cm.][map-error]

_An earlier flight, on 1 January, from above, without the roof and the floor. Gray is the real warehouse. On the left, the heading had drifted, so the
map is turned a little. On the right, RTAB-Map has corrected the drift at places that the drone saw again._

The [fixed route](#fixed-route) is shorter, so the position drifts less. One flight per row, on 25 December 2026 with earlier
RTAB-Map settings:

| Top speed | Distance | Largest position error | Median map error | Map points within 10 cm |
|---|---|---|---|---|
| 2 m/s | 60 m | 0.23 m | 2.7 cm | 94% |
| 1 m/s | 61 m | 0.86 m | 4.5 cm | 73% |

**Known limit:** the explorer plans with 0.55 m between the propellers and every obstacle, but the real gap shrinks to 0.23 to
0.29 m. The reason for the difference is not known yet.

**Earlier versions:** until 2 January, the color and depth images were blank whenever the drone faced diagonally, for about a
fifth of each flight, because of the 3D model around the camera lens. On 25 December a drone hit a stack of pallets after 10
minutes in the air, and on 2 January one passed 7 cm above another stack while its camera was blank. Of four full explorations
on 1 January, one ended early because `explorer` crashed, and one landed with a bent map, because RTAB-Map had confused two
places that look alike. All these causes except that of the 25 December crash, which is not certain, are fixed.

<p align="right">(<a href="#readme-top">back to top</a>)</p>



### Built With

* [![ROS 2][ROS2-shield]][ROS2-url]
* [![Gazebo][Gazebo-shield]][Gazebo-url]
* [![PX4][PX4-shield]][PX4-url]
* [![OpenVINS][OpenVINS-shield]][OpenVINS-url]
* [![RTAB-Map][RTABMap-shield]][RTABMap-url]
* [![Python][Python-shield]][Python-url]
* [![Docker][Docker-shield]][Docker-url]

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- GETTING STARTED -->
## Getting Started

Everything runs inside one Docker container, so ROS 2, Gazebo, and PX4 do not need to be installed on your machine.

### Prerequisites

* Linux with an X11 or XWayland desktop
* An NVIDIA GPU with its driver (tested on an RTX 3050 Laptop, 4 GB)
* About 12 GB of free disk space for the image, plus up to 1 GB for each recorded map
* Docker with Compose, the NVIDIA Container Toolkit, and `xhost`. On Arch Linux:
  ```sh
  sudo pacman -S docker docker-compose nvidia-container-toolkit xorg-xhost
  sudo nvidia-ctk runtime configure --runtime=docker
  sudo systemctl enable --now docker
  sudo systemctl restart docker
  ```

### Installation

1. Clone the repo
   ```sh
   git clone https://github.com/AbdillahHamzahAli/otonomus-drone-mapping.git
   cd otonomus-drone-mapping
   ```
2. Build the image. This compiles PX4 and only needs to be done once.
   ```sh
   ./dronectl rebuild
   ```
3. Build the ROS 2 workspace
   ```sh
   ./dronectl build
   ```
4. Check the installation
   ```sh
   ./dronectl test
   ```

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- USAGE EXAMPLES -->
## Usage

```sh
./dronectl sim      # terminal 1: Gazebo + PX4 + OpenVINS, wait for "Ready for takeoff"
./dronectl map      # terminal 2: build the 3D map, start it before flying
./dronectl explore  # terminal 3: explore, fly back, and land
./dronectl view     # optional: color image of the drone's camera
```

`map` overwrites `runs/map/rtabmap.db`, so move the folder first if you want to keep the last map. To fly again, stop `sim`
with Ctrl+C and start it again, so the drone returns to the start.

| Argument | Default | For | Meaning |
|---|---|---|---|
| `speed:=1.5` | `2.0` | `explore`, `fly` | top speed, m/s |
| `max_height:=4.0` | `4.8` | `explore` | highest flying height, m |
| `max_time:=300.0` | `900.0` | `explore` | fly back after this many seconds even if unfinished |
| `headless:=true` | `false` | `sim`, `map` | no window |
| `world:=<name>` | `gudang` | `sim`, `fly` | `sim/worlds/<name>.sdf` with `config/world_<name>.yaml` |
| `nav:=shadow` | `vio` | `sim` | fly on GPS with OpenVINS alongside, only for tuning OpenVINS |

Run `./dronectl help` for all commands. The command-line output is in Indonesian.

### Exploring

`explorer` divides the space into cells of 20 cm that are unknown, free, or occupied. Each time the drone stops, it scores up
to 400 reachable places in 36 directions by the unknown volume they would show, discounted by the time to get there, and
flies to the best one.

- Paths only cross cells that were seen to be free, with a margin of 0.55 m to obstacles and 0.2 m to unknown cells.
- While flying, the path ahead is checked against new images. If something is in the way, the drone brakes and replans.
- When RTAB-Map corrects the drift, the grid is rebuilt from stored depth images: old places move to where they really are
  from the drone, and what the drone has just seen stays. This takes 2 s early in a flight and 7 to 9 s at the end. Without
  `./dronectl map`, old obstacles stay where the drift has put them.
- It is done when no place would show more than 12 m³ of new space.
- The 1.2 m around the takeoff point is assumed to be free, because the camera cannot see it.
- If the position is lost, the drone lands where it is.

### Fixed Route

```sh
./dronectl fly      # terminal 3, instead of explore
```

The route is a list of points in `ws/src/drone_mapping/config/world_gudang.yaml`. It ends by repeating the start of the first
aisle, because RTAB-Map can only correct the drift when it sees the same view twice. After a change, `./dronectl test` checks
that the route keeps its distance to the racks, pillars, and crates.

### Exporting the Map

```sh
./dronectl cloud    # after stopping map with Ctrl+C
```

This writes `runs/map/peta_cloud.ply`, which opens in CloudCompare or MeshLab, and the same map without the drift correction.
It also prints the accuracy of both: the distance from each map point to the surface of the warehouse model.

### Automated Trials

Fly once without a window and print the position and map errors:

```sh
./dronectl trial map:=true                  # fixed route
./dronectl trial explore:=true map:=true    # exploration
scripts/batch.sh 3 speed:=2.0               # 3 flights, one line each in runs/batch.tsv
```

The results are in `runs/trial` and overwrite the last ones. `TRIAL_DIR=/project/runs/<name>` selects another folder.

To try OpenVINS settings without flying, record the stereo images once and replay them:

```sh
TRIAL_BAG=stereo ./dronectl trial    # 18 MB per second; TRIAL_BAG=full adds color and depth, about 85 MB per second
./dronectl bash /project/scripts/replay_vio.sh /project/runs/trial/bag num_pts=350
```

### Topics

| Topic | Contents |
|---|---|
| `/stereo/left`, `/stereo/right` | gray images for OpenVINS |
| `/camera/image` | color image |
| `/camera/depth_image` | distance in meters (`32FC1`), same pixels and time as the color image |
| `/camera/camera_info` | intrinsics |
| `/vio/odometry` | pose from OpenVINS |
| `/rtabmap/info`, `/rtabmap/mapGraph` | corrected poses from RTAB-Map to `explorer` |
| `/explore/path` | path from `explorer` to `pilot` |
| `/ground_truth` | true pose from Gazebo, only for measuring errors |

### Project Structure

| Path | Contents |
|---|---|
| `dronectl` | launcher for every command |
| `docker/` | image and container environment |
| `ws/src/drone_mapping/drone_mapping/pilot.py` | takes off, follows a route or the paths from `explorer`, lands |
| `ws/src/drone_mapping/drone_mapping/explorer.py` | exploration node |
| `ws/src/drone_mapping/drone_mapping/voxel_map.py`, `explore.py` | grid map, choice of the next view, path search |
| `ws/src/drone_mapping/drone_mapping/memory.py` | stored depth images, grid rebuilt after a drift correction |
| `ws/src/drone_mapping/drone_mapping/vio_bridge.py` | PX4 IMU to OpenVINS, pose back to PX4 |
| `ws/src/drone_mapping/drone_mapping/drone.py` | the drone model: x500 plus camera |
| `ws/src/drone_mapping/launch/map.launch.py` | RTAB-Map and its settings |
| `ws/src/drone_mapping/config/` | camera, OpenVINS settings, start position and route |
| `sim/worlds/gudang.sdf`, `sim/models/gudang/` | the warehouse, exported from Blender; do not edit |
| `scripts/` | automated trials, position and map errors, OpenVINS replay |

### Technical Notes

- All code uses ENU coordinates. PX4's NED frame only appears when messages are exchanged with PX4.
- The OpenVINS position starts at zero where the drone starts, facing +x.
- `explorer` works in the OpenVINS frame, the one the drone flies in, because the RTAB-Map frame jumps when a place is seen
  again. Corrections are therefore applied to old places and not to the drone.
- Do not attach anything visible around the camera lens in `drone.py`. With the OAK-D Lite mesh there, Gazebo sent blank color
  and depth images whenever the drone faced about 45° away from the axes of the world.
- The racks look alike, so two different places can match in hundreds of points. `map.launch.py` therefore drops every match
  that contradicts the OpenVINS path (`Optimizer/Robust`). This only works with a realistic `odom_tf_linear_variance`: if it is
  too small, correct matches are dropped as well.
- The noise values for OpenVINS fit the simulation, which has clean images and an IMU without bias. Measure them again for a
  real drone, see `config/openvins/`.
- The center of a 640 × 480 image is at (319.5, 239.5). With (320, 240) the drone seems to climb 1 mm per meter forward.
- `sim` writes the Gazebo model to `sim/models/x500_oakd` from `drone.py` and `config/camera.yaml`. Edit those two files, not
  the model.
- OpenVINS officially supports ROS 2 only up to Humble. `docker/Dockerfile` patches it for Jazzy, and also makes it publish
  its position before the drone first moves, because PX4 needs a position to take off.
- PX4 saves its parameters between sessions, so each `nav` mode in `sim.launch.py` sets every parameter it relies on.
- While landing, PX4 writes its own setpoints to the topic that `pilot.py` uses. The pilot must stop sending once PX4 is in
  land mode, otherwise the drone hovers instead of landing.
- The PX4 version and the `px4_msgs` branch in `docker/Dockerfile` must match.
- Do not run another PX4 simulation at the same time: both would use the same port (UDP 8888).

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- ROADMAP -->
## Roadmap

- [x] Flight without GPS
- [x] Colored 3D map along a fixed route
- [x] Drift correction in the map when a place is seen again
- [x] Choice of the next view and paths around obstacles
- [x] Full exploration of the warehouse with return and landing
- [x] Explorations longer than 10 minutes
- [ ] The planned distance to obstacles also in the real flight
- [ ] Depth noise like on a real OAK-D Lite

See the [open issues](https://github.com/AbdillahHamzahAli/otonomus-drone-mapping/issues) for proposed features and known issues.

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- CONTRIBUTING -->
## Contributing

Contributions are **greatly appreciated**. If you have a suggestion, fork the repo and create a pull request, or open an
issue with the tag "enhancement".

1. Fork the Project
2. Create your Feature Branch (`git checkout -b feature/AmazingFeature`)
3. Run the tests (`./dronectl test`) and at least one flight (`./dronectl trial map:=true`)
4. Commit your Changes (`git commit -m 'Add some AmazingFeature'`)
5. Push to the Branch (`git push origin feature/AmazingFeature`)
6. Open a Pull Request

<p align="right">(<a href="#readme-top">back to top</a>)</p>

### Top contributors:

<a href="https://github.com/AbdillahHamzahAli/otonomus-drone-mapping/graphs/contributors">
  <img src="https://contrib.rocks/image?repo=AbdillahHamzahAli/otonomus-drone-mapping" alt="contrib.rocks image" />
</a>



<!-- LICENSE -->
## License

Distributed under the MIT License. See [`LICENSE`](LICENSE) for more information.

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- CONTACT -->
## Contact

Hamzah Ali Abdillah - [@AbdillahHamzahAli](https://github.com/AbdillahHamzahAli)

Project Link: [https://github.com/AbdillahHamzahAli/otonomus-drone-mapping](https://github.com/AbdillahHamzahAli/otonomus-drone-mapping)

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- ACKNOWLEDGMENTS -->
## Acknowledgments

* [PX4-gazebo-models](https://github.com/PX4/PX4-gazebo-models), the x500 and OAK-D Lite models
* [OpenVINS](https://github.com/rpng/open_vins), the position from the stereo images and the IMU
* [RTAB-Map](https://github.com/introlab/rtabmap), the 3D map
* [Micro XRCE-DDS Agent](https://github.com/eProsima/Micro-XRCE-DDS-Agent), the bridge between PX4 and ROS 2
* [Autonomous Racing Drone](https://github.com/AbdillahHamzahAli/autonomous-racing-drone), the project this one grew out of
* [Best-README-Template](https://github.com/othneildrew/Best-README-Template)

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- MARKDOWN LINKS & IMAGES -->
[contributors-shield]: https://img.shields.io/github/contributors/AbdillahHamzahAli/otonomus-drone-mapping.svg?style=for-the-badge
[contributors-url]: https://github.com/AbdillahHamzahAli/otonomus-drone-mapping/graphs/contributors
[forks-shield]: https://img.shields.io/github/forks/AbdillahHamzahAli/otonomus-drone-mapping.svg?style=for-the-badge
[forks-url]: https://github.com/AbdillahHamzahAli/otonomus-drone-mapping/network/members
[stars-shield]: https://img.shields.io/github/stars/AbdillahHamzahAli/otonomus-drone-mapping.svg?style=for-the-badge
[stars-url]: https://github.com/AbdillahHamzahAli/otonomus-drone-mapping/stargazers
[issues-shield]: https://img.shields.io/github/issues/AbdillahHamzahAli/otonomus-drone-mapping.svg?style=for-the-badge
[issues-url]: https://github.com/AbdillahHamzahAli/otonomus-drone-mapping/issues
[license-shield]: https://img.shields.io/github/license/AbdillahHamzahAli/otonomus-drone-mapping.svg?style=for-the-badge
[license-url]: https://github.com/AbdillahHamzahAli/otonomus-drone-mapping/blob/main/LICENSE
[map]: images/map.webp
[map-error]: images/map-error.png
[how-it-works]: images/how-it-works.png
[ROS2-shield]: https://img.shields.io/badge/ROS_2_Jazzy-22314E?style=for-the-badge&logo=ros&logoColor=white
[ROS2-url]: https://docs.ros.org/en/jazzy/
[Gazebo-shield]: https://img.shields.io/badge/Gazebo_Harmonic-F58113?style=for-the-badge&logo=gazebo&logoColor=white
[Gazebo-url]: https://gazebosim.org/
[PX4-shield]: https://img.shields.io/badge/PX4_v1.18-0A1E3C?style=for-the-badge
[PX4-url]: https://px4.io/
[OpenVINS-shield]: https://img.shields.io/badge/OpenVINS-2F9E44?style=for-the-badge
[OpenVINS-url]: https://docs.openvins.com/
[RTABMap-shield]: https://img.shields.io/badge/RTAB--Map-0C8599?style=for-the-badge
[RTABMap-url]: https://introlab.github.io/rtabmap/
[Python-shield]: https://img.shields.io/badge/Python_3.12-3776AB?style=for-the-badge&logo=python&logoColor=white
[Python-url]: https://www.python.org/
[Docker-shield]: https://img.shields.io/badge/Docker-2496ED?style=for-the-badge&logo=docker&logoColor=white
[Docker-url]: https://www.docker.com/
