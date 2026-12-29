<p align="center">
  <a href="https://polka-ros.github.io/"><img src="https://raw.githubusercontent.com/Pana1v/polka/media/banner.png" alt="POLKA, beside a room scanned by three lidars" width="800"/></a>
</p>

<h3 align="center">Every lidar on your robot, as one clean cloud.</h3>

<p align="center">
  <a href="https://polka-ros.github.io/">Docs</a> &nbsp;·&nbsp;
  <a href="#install">Install</a> &nbsp;·&nbsp;
  <a href="#quick-start">Quick start</a> &nbsp;·&nbsp;
  <a href="https://polka-ros.github.io/configuration.html">Configuration</a> &nbsp;·&nbsp;
  <a href="https://polka-ros.github.io/performance.html">Performance</a>
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS_2-Humble_|_Jazzy_|_Kilted_|_Lyrical_|_Rolling-111111?style=flat-square&labelColor=000000&logo=ros&logoColor=white" alt="ROS 2 Humble, Jazzy, Kilted, Lyrical and Rolling"/>
  <img src="https://img.shields.io/badge/CUDA-optional-111111?style=flat-square&labelColor=000000&logo=nvidia&logoColor=white" alt="CUDA optional"/>
  <a href="LICENSE"><img src="https://img.shields.io/github/license/Pana1v/polka?style=flat-square&labelColor=000000&color=111111" alt="License: Apache-2.0"/></a>
</p>

<p align="center">
  <img src="https://raw.githubusercontent.com/Pana1v/polka/media/polka.gif" width="800" alt="Three lidar clouds merge into one room, deskew halves the gap between doubled walls, and the result is published as one cloud and one 2D scan. Then the output filters scroll past: range, angle, inverted angle, box, height, footprint and voxel, each with the number of points it keeps."/>
  <br/>
  <sub>Real polka output: three lidars on an articulated vehicle, mid-turn. Ceiling hidden for the view.</sub>
</p>

POLKA is a ROS 2 node that merges lidars. It takes the place of a relay, filter, transform, merge and downsample chain, and hands SLAM and navigation a single topic.

**State-of-the-art deskew speed: 3.3 ns per point on one CPU core.** That is 1.5 to 7x faster than the deskew step in GLIM, rko_lio and LIO-SAM, on the same public clouds and the same machine. [See the benchmarks](https://polka-ros.github.io/performance.html#deskew-against-other-stacks).

## What it does

<table>
<tr><td><b>Merge</b></td><td>Mix 3D <code>PointCloud2</code> and 2D <code>LaserScan</code> sources freely. Live TF places each cloud at its own timestamp, even when a lidar rides a moving joint.</td></tr>
<tr><td><b>Deskew</b></td><td>Correct every point for motion during the scan, using an IMU per robot or per lidar, plus odometry if you have it. Gyro bias is learned whenever the robot stands still.</td></tr>
<tr><td><b>Filter</b></td><td>Crop by range, angle or box, per lidar and again on the output. Then cap the height, clear the robot's footprint and thin with a voxel grid.</td></tr>
<tr><td><b>Publish</b></td><td>One cloud, one flattened 2D scan, or both, with your choice of QoS, optional per-point times and <code>point_cloud_transport</code> compression.</td></tr>
<tr><td><b>Accelerate</b></td><td>Deskew takes 3.3 ns per point for rotation, 4.4 with translation, in any point order. CUDA runs the whole merge when a GPU is present and falls back to CPU when not. On Lyrical and newer, the merged cloud can stay in GPU memory.</td></tr>
<tr><td><b>Operate</b></td><td>Change filters, outputs and even the lidar list live with <code>ros2 param set</code>. Watch rates, lag and drift on <code>/diagnostics</code> or in the <code>polka_monitor</code> terminal dashboard. Run it standalone or as a component.</td></tr>
</table>

## Install

```bash
sudo apt install ros-${ROS_DISTRO:?source your ROS setup.bash first}-polka
```

That is the CPU build from the official ROS repository. For CUDA, add the polka repository first (amd64, needs only the NVIDIA driver):

```bash
sudo curl -fsSL https://polka-ros.github.io/polka.gpg -o /usr/share/keyrings/polka.gpg
echo "deb [arch=amd64 signed-by=/usr/share/keyrings/polka.gpg] https://polka-ros.github.io $(. /etc/os-release && echo $VERSION_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/polka.list
sudo apt update && sudo apt install ros-${ROS_DISTRO:?source your ROS setup.bash first}-polka
```

<details>
<summary>Build from source</summary>

Use the branch named after your distro. The CUDA engine is built when `nvcc` is found.

```bash
git clone -b humble https://github.com/Pana1v/polka.git ~/ros2_ws/src/polka
cd ~/ros2_ws && colcon build --packages-select polka
```

</details>

## Quick start

Name your lidars and the frame you want them in. Each one needs a TF to that frame.

```yaml
# my_robot.yaml
polka:
  ros__parameters:
    output_frame_id: base_link
    source_names: [front, rear]
    sources:
      front: {topic: /front/points, type: pointcloud2}
      rear: {topic: /rear/scan, type: laserscan}
```

```bash
ros2 launch polka polka.launch.py config_file:=my_robot.yaml
```

The merged cloud is on `/polka/merged_cloud`. Filters, deskew and the 2D scan stay off until you turn them on: see [Configuration](https://polka-ros.github.io/configuration.html), or [`detailed_params.yaml`](config/detailed_params.yaml) for every parameter.

## Credits

Adapted from my pointcloud_merger for the ISRO Robotics Challenge 2024. The deskew motion model is inspired by [rko_lio](https://github.com/PRBonn/rko_lio) ([arXiv:2509.06593](https://arxiv.org/pdf/2509.06593)). The recording in the demo was shared by [@kyrie2to11](https://github.com/kyrie2to11) in [#2](https://github.com/Pana1v/polka/issues/2).

Apache-2.0. Contributing across distros: [MAINTAINING.md](MAINTAINING.md). If polka helps you, a star helps others find it.
