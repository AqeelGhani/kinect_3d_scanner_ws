# Kinect V1 3D Object Reconstruction Workspace (`kinect_3d_scanner_ws`)

A complete, real-time **3D RGB-D Object Reconstruction System** for **ROS 2 Jazzy**, built around the **Microsoft Xbox 360 Kinect v1** (`libfreenect`) and **Open3D C++ TSDF Fusion (`v0.19.0`)** with pluggable **CUDA GPU** and **CPU** execution backends.

This meta-repository orchestrates the entire scanning stack inside a single multi-threaded ROS 2 composable container (`component_container_mt`) with intra-process zero-copy image transport, hot-plug USB device resilience, real-time GPU VRAM out-of-memory (OOM) guards, and one-command `.ply` triangle mesh export.

![Kinect 3D Scanner Demo](https://github.com/user-attachments/assets/a1d1489a-ae3a-4f6c-81b5-d179e88b9c28)

---

## Table of Contents

1. [Workspace Architecture & Sub-Repositories](#workspace-architecture--sub-repositories)
2. [Directory Layout](#directory-layout)
3. [System & Hardware Prerequisites](#system--hardware-prerequisites)
4. [Step-by-Step Native Library & Workspace Setup](#step-by-step-native-library--workspace-setup)
   - [Step 1: Build `libfreenect` from Source](#step-1-build-libfreenect-from-source-required-for-kinect-v1)
   - [Step 2: Build Open3D C++ (`v0.19.0`) from Source](#step-2-build-open3d-c-v0190-from-source-required)
   - [Step 3: Clone Workspace, Import Repos & Build with `colcon`](#step-3-clone-workspace-import-repos--build-with-colcon)
5. [Running the 3D Scanner & Workflow](#running-the-3d-scanner--workflow)
6. [ROS 2 Interfaces (Topics, Services & TF)](#ros-2-interfaces-topics-services--tf)
7. [Configuration & Hardware Tuning (`scanner.yaml`)](#configuration--hardware-tuning-scanneryaml)
8. [Camera Calibration](#camera-calibration)
9. [Output Example](#output-example)
10. [Troubleshooting](#troubleshooting)
11. [License](#license)

---

## Workspace Architecture & Sub-Repositories

This workspace integrates three modular ROS 2 packages managed via `vcstool` (`scanner.repos`):

| Repository | ROS 2 Package | Core Responsibilities |
| :--- | :--- | :--- |
| [`kinectv1_ros2`](https://github.com/AqeelGhani/kinectv1_ros2) | `kinectv1_ros2` | Resilient C++17 `libfreenect` driver (`kinectv1_ros2::KinectV1ROS2Pub`) featuring USB hot-plug auto-reconnect, a 3-second stream stall watchdog, `camera_info_manager` integration, and hardware-registered RGB (`rgb8`) + depth (`16UC1`) streaming at 30 Hz. |
| [`object_reconstructor_ros2`](https://github.com/AqeelGhani/object_reconstructor_ros2) | `object_reconstructor_ros2` | Open3D C++ composable node (`object_reconstructor_ros2::ReconstructorNode`) performing multi-scale hybrid RGB-D visual odometry, Point-to-Plane ICP refinement, local relocalization, TSDF fusion (`CudaBackend` or `CpuBackend`), VRAM OOM monitoring, and Marching Cubes `.ply` export. |
| [`kinect_3d_scanner_bringup`](https://github.com/AqeelGhani/kinect_3d_scanner_bringup) | `kinect_3d_scanner_bringup` | System integration package containing `scanner.launch.py`, unified YAML tuning (`config/scanner.yaml`), static optical frame transforms, and Kinect RGB intrinsic calibration (`config/calibration/kinect_rgb.yaml`). |

### End-to-End System Pipeline

![Kinect 3D Scanner Pipeline](https://github.com/user-attachments/assets/4dac511a-59ab-4d2f-8e3a-4a93eb8d9ecb)

---

## Directory Layout

```text
kinect_3d_scanner_ws/
├── saved_mesh/
│   └── .gitkeep                     # Default output directory for exported .ply triangle meshes
├── src/
│   ├── .gitkeep                     # Keeps src/ tracked prior to vcstool import
│   ├── kinectv1_ros2/               # Cloned via scanner.repos
│   ├── object_reconstructor_ros2/   # Cloned via scanner.repos
│   └── kinect_3d_scanner_bringup/   # Cloned via scanner.repos
├── .gitignore
├── LICENCE                          # MIT License
├── README.md
└── scanner.repos                    # vcstool manifest for all workspace repositories
```

---

## System & Hardware Prerequisites

* **Operating System:** Ubuntu 24.04 LTS (Noble Numbat)
* **ROS 2 Distribution:** **ROS 2 Jazzy Jalisco** (`ros-jazzy-desktop`)
* **Sensor Hardware:** Microsoft Xbox 360 Kinect v1 (Model `1414`, `1473`, or Kinect for Windows) with external 12V AC/USB power adapter
* **Compute Hardware:**
  * **GPU Mode (`use_cuda: true`):** NVIDIA GPU with CUDA Compute Capability $\ge 6.0$, at least **4 GB VRAM** (tested on RTX 3050 Mobile 4 GB), and **CUDA Toolkit 12.x**
  * **CPU Mode (`use_cuda: false`):** Multi-core x86_64 processor (no NVIDIA GPU required)
* **Native C++ Libraries (Built from Source):**
  * `libfreenect` (must be built from source; `apt` versions have known USB/firmware stability bugs)
  * `Open3D` C++ (`v0.19.0` recommended; must be built from source with `GLIBCXX_USE_CXX11_ABI=ON`)

---

## Step-by-Step Native Library & Workspace Setup

### Step 1: Build `libfreenect` from Source (Required for Kinect v1)

> **Warning:** **Do not install `libfreenect-dev` via `apt`.** Packaged `apt` releases cause firmware and USB streaming instability on Kinect v1 hardware. Build `libfreenect` from source instead (see the full Linux guide in [`kinectv1_ros2/docs/libfreenect_ubuntu_linux_documentation.md`](https://github.com/AqeelGhani/kinectv1_ros2/blob/main/docs/libfreenect_ubuntu_linux_documentation.md)).

1. **Install USB build dependencies and compile `libfreenect`:**
   ```bash
   sudo apt update
   sudo apt install -y build-essential cmake git libusb-1.0-dev pkg-config

   git clone https://github.com/OpenKinect/libfreenect.git
   cd libfreenect
   mkdir build && cd build
   cmake .. -DBUILD_REDIST_PACKAGE=OFF -DCMAKE_INSTALL_PREFIX=/usr/local
   make -j$(nproc)
   sudo make install
   sudo ldconfig
   ```

2. **Configure Kinect v1 USB permissions (`udev`) so the driver runs without `sudo`:**
   ```bash
   sudo usermod -aG plugdev,video $USER

   sudo tee /etc/udev/rules.d/51-kinect.rules > /dev/null << 'EOF'
   # Xbox NUI Motor (Model 1414)
   SUBSYSTEM=="usb", ATTR{idVendor}=="045e", ATTR{idProduct}=="02b0", MODE="0666"
   # Xbox NUI Audio
   SUBSYSTEM=="usb", ATTR{idVendor}=="045e", ATTR{idProduct}=="02ad", MODE="0666"
   # Xbox NUI Camera
   SUBSYSTEM=="usb", ATTR{idVendor}=="045e", ATTR{idProduct}=="02ae", MODE="0666"
   # Xbox NUI Motor (Model 1473)
   SUBSYSTEM=="usb", ATTR{idVendor}=="045e", ATTR{idProduct}=="02c2", MODE="0666"
   # Kinect for Windows
   SUBSYSTEM=="usb", ATTR{idVendor}=="045e", ATTR{idProduct}=="02be", MODE="0666"
   SUBSYSTEM=="usb", ATTR{idVendor}=="045e", ATTR{idProduct}=="02bf", MODE="0666"
   EOF

   sudo udevadm control --reload-rules && sudo udevadm trigger
   ```
   *(Unplug and replug the Kinect v1 USB cable after applying the udev rules.)*

---

### Step 2: Build Open3D C++ (`v0.19.0`) from Source (Required)

> **Important Notes:**
> 1. **Version Pin (`v0.19.0`):** Use **`v0.19.0`**. Known regressions in `v0.20.0` can affect runtime execution in this pipeline.
> 2. **Why Source Build is Mandatory:** Ubuntu 24.04 does not provide `libopen3d-dev` in `apt`, and prebuilt Open3D C++ binaries omit CUDA support and compile with the legacy C++03 ABI (`GLIBCXX_USE_CXX11_ABI=OFF`), which causes linker errors with ROS 2 Jazzy.

```bash
sudo apt update
sudo apt install -y libx11-dev libxrandr-dev libxinerama-dev \
  libxcursor-dev libxi-dev libgl1-mesa-dev libglu1-mesa-dev

git clone https://github.com/isl-org/Open3D.git
cd Open3D && git checkout v0.19.0
mkdir build && cd build

cmake .. \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_CUDA_MODULE=ON \
  -DBUILD_SHARED_LIBS=ON \
  -DGLIBCXX_USE_CXX11_ABI=ON \
  -DBUILD_PYTHON_MODULE=OFF \
  -DCMAKE_INSTALL_PREFIX=/usr/local

make -j$(nproc)
sudo make install
sudo ldconfig
```

*(If building on a CPU-only machine without an NVIDIA GPU or CUDA Toolkit, replace `-DBUILD_CUDA_MODULE=ON` with `-DBUILD_CUDA_MODULE=OFF`.)*

| CMake Flag | Setting | Why It Is Required |
| :--- | :--- | :--- |
| `BUILD_CUDA_MODULE` | `ON` | Enables `VoxelBlockGrid`, CUDA multi-scale odometry, and tensor ICP for `CudaBackend`. |
| `GLIBCXX_USE_CXX11_ABI` | `ON` | Matches Ubuntu 24.04 / ROS 2 Jazzy `std::string` ABI to prevent `undefined reference` linker errors. |
| `BUILD_SHARED_LIBS` | `ON` | Builds `libOpen3D.so` so `ReconstructorNode` can be dynamically loaded into `component_container_mt`. |
| `BUILD_PYTHON_MODULE` | `OFF` | Skips Python wheel generation and significantly cuts C++ compilation time. |

---

### Step 3: Clone Workspace, Import Repos & Build with `colcon`

1. **Install ROS 2 build and multi-repo management tools:**
   ```bash
   sudo apt update
   sudo apt install -y python3-vcstool python3-rosdep python3-colcon-common-extensions
   ```

2. **Clone `kinect_3d_scanner_ws` and import all three package repositories into `src/`:**
   ```bash
   git clone https://github.com/AqeelGhani/kinect_3d_scanner_ws.git
   cd kinect_3d_scanner_ws

   # Imports kinectv1_ros2, object_reconstructor_ros2, and kinect_3d_scanner_bringup
   vcs import src < scanner.repos
   ```

3. **Install ROS 2 & system dependencies via `rosdep` and compile:**
   ```bash
   source /opt/ros/jazzy/setup.bash

   sudo rosdep init 2>/dev/null || true
   rosdep update
   rosdep install --from-paths src --ignore-src -r -y

   colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
   source install/setup.bash
   ```
   *(Note: `Open3D` and `libfreenect` are intentionally omitted from `package.xml` because both are installed from source into `/usr/local`; `rosdep` automatically installs `Eigen3`, `OpenCV`, `cv_bridge`, `image_transport`, `camera_info_manager`, and all required ROS 2 packages.)*

---

## Running the 3D Scanner & Workflow

### 1. Launch the Scanner Pipeline

Run from the root of `kinect_3d_scanner_ws` so relative export paths (e.g., `saved_mesh/reconstructed_testing.ply`) resolve directly into the tracked `saved_mesh/` folder:

```bash
cd ~/kinect_3d_scanner_ws
source install/setup.bash
mkdir -p saved_mesh
ros2 launch kinect_3d_scanner_bringup scanner.launch.py
```

### 2. Visualize Live Reconstruction in RViz2

![Object Reconstructor Demo](https://github.com/user-attachments/assets/536e4f15-c36f-4214-9af8-fdc2e06b4b9f)

Open `rviz2` in a second terminal and configure:

| RViz2 Setting / Display | Configuration | Purpose |
| :--- | :--- | :--- |
| **Global Options → Fixed Frame** | `world` | Anchors the reconstructed TSDF volume in world coordinates. |
| **TF** | Enable `world`, `kinect_link`, `kinect_rgb_optical_frame` | Visualizes live 6-DoF camera tracking pose. |
| **PointCloud2 (Live)** | Topic: `/reconstructor/points`, Reliability: `Best Effort` | Real-time per-frame RGB-D preview (active even while paused). |
| **PointCloud2 (Accumulated)** | Topic: `/reconstructor/accumulated_points`, Reliability: `Reliable`, Color Transformer: `RGB8` | Fused 3D TSDF surface model updated every `publish_interval` frames. |

### 3. Recommended Scanning & Export Workflow

1. **Prepare the Scene:** Place the target object on a textured surface **0.5 m – 1.2 m** away from the Kinect v1. Avoid featureless white walls or glossy/jet-black surfaces that produce sparse depth returns.
2. **Capture smoothly:** Orbit the Kinect steadily around the object (`< 0.12 m` translation and `< 15°` rotation per frame).
3. **Recovering from Tracking Loss:** If you move too quickly, tracking pauses automatically without corrupting the TSDF volume. Hold the sensor steady near your last tracked angle—coarse-to-fine ICP local relocalization will re-lock and verify 2 consecutive frames before resuming fusion.
4. **Pause & Export `.ply` Mesh:**
   ```bash
   # 1. Freeze TSDF integration so Marching Cubes extracts a clean static volume
   ros2 service call /reconstructor/pause std_srvs/srv/SetBool "{data: true}"

   # 2. Export triangle mesh with vertex normals to saved_mesh/
   ros2 service call /reconstructor/save_mesh std_srvs/srv/Trigger "{}"
   ```
5. **Start a New Scan:**
   ```bash
   ros2 service call /reconstructor/reset std_srvs/srv/Trigger "{}"
   ```

---

## ROS 2 Interfaces (Topics, Services & TF)

### Topics

| Topic | Type | QoS | Publisher / Subscriber | Description |
| :--- | :--- | :--- | :--- | :--- |
| `/kinect/video/image_raw` | `sensor_msgs/msg/Image` | SensorData | `kinect_v1_node` $\rightarrow$ `reconstructor_node` | Registered RGB image (`rgb8`, $640 \times 480$) |
| `/kinect/depth/image_raw` | `sensor_msgs/msg/Image` | SensorData | `kinect_v1_node` $\rightarrow$ `reconstructor_node` | Hardware-registered depth map (`16UC1`, mm) |
| `/kinect/video/camera_info` | `sensor_msgs/msg/CameraInfo` | SensorData | `kinect_v1_node` $\rightarrow$ `reconstructor_node` | Camera intrinsics (`K` matrix; locked once on startup) |
| `/reconstructor/points` | `sensor_msgs/msg/PointCloud2` | SensorData | `reconstructor_node` | Live single-frame colored cloud in optical frame (computed only when subscribed) |
| `/reconstructor/accumulated_points` | `sensor_msgs/msg/PointCloud2` | Reliable | `reconstructor_node` | Fused TSDF point cloud in `world` frame |

### Services

| Service | Type | Description |
| :--- | :--- | :--- |
| `/reconstructor/pause` | `std_srvs/srv/SetBool` | Pauses (`true`) or resumes (`false`) tracking and TSDF integration while keeping live preview active |
| `/reconstructor/save_mesh` | `std_srvs/srv/Trigger` | Extracts a triangle mesh via Marching Cubes (`weight >= 2.0`), computes vertex normals, and writes to `output_mesh_path` |
| `/reconstructor/reset` | `std_srvs/srv/Trigger` | Clears the TSDF volume, resets odometry pose to origin, and automatically unpauses scanning |

### TF Tree

```text
world  ──(dynamic: /tf from reconstructor_node)──►  kinect_link  ──(static: roll=-π/2, yaw=-π/2)──►  kinect_rgb_optical_frame
```

---

## Configuration & Hardware Tuning (`scanner.yaml`)

All runtime parameters for both nodes are centralized in `src/kinect_3d_scanner_bringup/config/scanner.yaml`.

### Hardware Presets for `reconstructor_node`

| Parameter | CPU-Only Default | 4 GB VRAM GPU (Laptop) | 8+ GB VRAM GPU (Desktop) |
| :--- | :--- | :--- | :--- |
| `use_cuda` | `false` | `true` | `true` |
| `cuda_block_count` | *unused* | `18000` – `22000` | `50000` – `80000` |
| `voxel_length` | `0.006` (6 mm) | `0.004` (4 mm) | `0.003` (3 mm) |
| `sdf_trunc` | `0.030` (30 mm) | `0.020` (20 mm) | `0.015` (15 mm) |
| `tsdf_max_depth_m` | `1.35` m | `1.05` – `1.35` m | `1.50` – `1.80` m |
| `min_free_vram_mb` | *unused* | `600.0` MB | `800.0` MB |
| `odo_downsample_factor` | `4` | `4` | `2` or `4` |
| `output_mesh_path` | `saved_mesh/reconstructed_testing.ply` | `saved_mesh/reconstructed_testing.ply` | `saved_mesh/reconstructed_testing.ply` |

> **Important Configuration Notes:**
> * **Path Format:** Ensure `output_mesh_path` in `scanner.yaml` uses a relative path (`saved_mesh/reconstructed_testing.ply`) rather than a leading slash (`/saved_mesh/...`), unless you have created and granted write permissions to a root-level directory.
> * **Truncation Ratio:** Keep `sdf_trunc` at **4× to 5× `voxel_length`**. Smaller ratios cause holes under Kinect v1 depth noise, while larger ratios consume extra GPU voxel blocks.
> * **Using Other RGB-D Cameras:** `reconstructor_node` is sensor-agnostic—update `rgb_topic`, `depth_topic`, and `camera_info_topic` in `scanner.yaml` to use any registered `rgb8` + `16UC1` (mm) camera (e.g., Intel RealSense or Orbbec).

---

## Camera Calibration

Default RGB intrinsics are stored in `src/kinect_3d_scanner_bringup/config/calibration/kinect_rgb.yaml`. For accurate metric scale and tight loop closure during 360° scans, calibrate your specific Kinect unit using ROS 2 `camera_calibration` (or `Kalibr`):

```bash
ros2 run camera_calibration cameracalibrator \
  --size 8x6 --square 0.025 \
  --ros-args -r image:=/kinect/video/image_raw
```

Save the resulting YAML calibration file to `src/kinect_3d_scanner_bringup/config/calibration/kinect_rgb.yaml`.

---

## Output Example

![3D Kinect Scanner Example 1](https://github.com/user-attachments/assets/95b65e88-0246-4837-91e7-e5c134cd59a0)

![3D Kinect Scanner Example 2](https://github.com/user-attachments/assets/2d86b7fb-b22f-4f0c-95cf-48c2cc92700c)

![3D Kinect Scanner Example 3](https://github.com/user-attachments/assets/157267a6-e506-4d9a-8f51-04c88e09b756)

![3D Kinect Scanner Example 4](https://github.com/user-attachments/assets/ebb84f2c-9764-461b-9f90-8cb2e6f29cc1)

## Troubleshooting

| Symptom | Likely Cause | Resolution |
| :--- | :--- | :--- |
| **Kinect v1 fails to open USB device or stalls** | Missing `udev` permissions, `apt`-installed `libfreenect`, or USB host bandwidth saturation. | Verify `lsusb` lists `045e:02ae`, ensure `libfreenect` was compiled from source, reload `51-kinect.rules`, and plug the Kinect directly into a motherboard USB port. |
| **`undefined reference` linker errors on Open3D symbols** | Open3D was compiled with `GLIBCXX_USE_CXX11_ABI=OFF` or prebuilt archives were used. | Rebuild Open3D `v0.19.0` from source with `-DGLIBCXX_USE_CXX11_ABI=ON -DBUILD_SHARED_LIBS=ON` and run `sudo make install && sudo ldconfig`. |
| **`Auto-paused before VRAM OOM` warning** | Active voxel blocks hit `85%` of `cuda_block_count` or free GPU VRAM dipped below `min_free_vram_mb`. | Export your current scan immediately via `/reconstructor/save_mesh`, then call `/reconstructor/reset` to free VRAM. Lower `tsdf_max_depth_m` or increase `voxel_length` for larger objects. |
| **`Failed to write mesh` / `TSDF volume is empty`** | `output_mesh_path` starts with `/` without permissions, the directory doesn't exist, or fewer than 2 overlapping frames fused. | Use a relative path (`saved_mesh/...`), verify `mkdir -p saved_mesh`, and capture at least 2 overlapping frames before pausing. |
| **No point cloud visible in RViz2** | `Fixed Frame` is not set to `world` or QoS reliability policy mismatches. | Set **Fixed Frame** to `world`, set `/reconstructor/points` reliability to `Best Effort`, and set `/reconstructor/accumulated_points` reliability to `Reliable`. |

---

## License

This workspace and its sub-repositories are licensed under the **MIT License** — see [`LICENCE`](LICENCE) for details.
