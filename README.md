# MPC Controller Plugin

![ROS2][ros2-jazzy-badge]
[![License: MIT][mit-license-badge]](LICENSE.md)

A **Model Predictive Control (MPC)** path-following controller for mobile robots with unicycle kinematics, implemented as a [Nav2 controller plugin][nav2-controller-plugin]. Computes optimal linear and angular velocity commands `[v, w]` by solving a **quadratic programming (QP) problem** at each control step, subject to kinematic and velocity constraints.


## Prerequisites

- [ROS 2][ros2-jazzy]: Jazzy
- [Nav2][nav2-jazzy]: Jazzy
- [OSQP][osqp]: QP solver
- [Eigen][eigen]: Linear algebra library


## Installation

### Build OSQP from Source

> [!NOTE]
> The ROS 2 `osqp_vendor` package for the Jazzy distribution is outdated, so building OSQP from source is recommended.

Quick guide to building and installing OSQP from source on Linux:

1. Remove the existing OSQP vendor if it was installed before:
    ```shell
    sudo apt remove ros-jazzy-osqp-vendor
    ```

2. Clone the repository:
    ```shell
    git clone --recursive https://github.com/osqp/osqp
    cd osqp
    ```

3. Build the OSQP project:
    ```shell
    mkdir build
    cd build
    cmake -G "Unix Makefiles" -DOSQP_ENABLE_PRINTING:=OFF ..
    make
    ```

    > [!NOTE]
    > Set the `OSQP_ENABLE_PRINTING` environment variable to suppress debug output in the terminal when launching ROS 2 nodes.

4. Install the library:
    ```shell
    sudo make install
    ```

    See the official [osqp documentation][osqp-docs-install] for detailed installation options and build instructions.

### Build and Install MPC Plugin

1. Clone the repository:

    ```shell
    git clone https://github.com/AJedancov/mpc_controller_plugin.git
    cd mpc_controller_plugin
    ```

2. Install dependencies:

    ```shell
    rosdep install --from-paths mpc_controller/src --ignore-src -y
    ```

3. Build the package:

    ```shell
    colcon build --symlink-install
    ```

4. Source the package:

    ```shell
    source install/setup.sh
    ```

    > [!NOTE]
    > Source `install/setup.sh` in every new terminal.


## Running Example

1. Update Nav2 configuration file (typically `nav2_params.yaml`) to use the MPC controller as a main controller. You can find an example in `mpc_controller/config/mpc_controller_params.yaml` or use a predefined parameter file with the `params_file` launch argument, as shown below.

2. Run Nav2 demo with TurtleBot3.

    Set the TurtleBot3 model:

    ```shell
    export TURTLEBOT3_MODEL=burger
    ```

    Launch Nav2 using the parameter file:

    ```shell
    ros2 launch nav2_bringup tb3_simulation_launch.py \
    headless:=False \
    params_file:=mpc_controller/config/nav2_params_with_mpc_controller.yaml
    ```

    Set the initial TurtleBot3 pose `[-2.0, -0.5]`:

    ```shell
    ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
    "{
        header: {frame_id: map}, 
        pose: {
            pose: {
                position: {x: -2.0, y: -0.5, z: 0.0}, 
                orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
            }
        }
    }"
    ```

    Send the Goal pose `[0.5, 0.5]`:

    ```shell
    ros2 action send_goal --feedback /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{
        pose: {
            header: {frame_id: map}, 
            pose: {
                position: {x: 0.5, y: 0.5, z: 0.0}, 
                orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
            }
        }
    }"
    ```


## License
This project is licensed under the [MIT License](./LICENSE.md).  

[ros2-jazzy-badge]: https://img.shields.io/badge/ROS2-Jazzy-blue
[mit-license-badge]: https://img.shields.io/badge/License-MIT-green.svg
[nav2-controller-plugin]: https://docs.nav2.org/rolling/tutorials/plugin_tutorials/writing_new_controller_plugin/writing_new_controller_plugin/
[ros2-jazzy]: https://docs.ros.org/en/jazzy/index.html
[nav2-jazzy]: https://docs.nav2.org/jazzy/
[osqp]: https://osqp.org/docs/
[eigen]: https://libeigen.gitlab.io/documentation/
[osqp-docs-install]: https://osqp.org/docs/get_started/index.html
