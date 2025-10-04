# TurtleBot3 Navigation Comparison Package

This package implements and compares three different navigation architectures (Hybrid, Reactive, and SPA) for the TurtleBot3 robot in two different simulation environments.

## Device Specs

**Recommended System Requirements:**

- **OS:** Linux Ubuntu 24.04.3 (Noble Numbat) - for ROS2 Jazzy Jalisco
- **Kernel Version:** Linux 6.14.0-32-generic
- **Processor:** 12th Gen Intel® Core™ i7-12700H × 20
- **Memory:** 16 GB
- **GPU:** NVIDIA GeForce RTX™ 3050 Ti Laptop GPU (Install GPU drivers for Linux)
  - *A dedicated GPU is very much recommended for running 3D simulators like Gazebo*
- **Windowing System:** X11 (64 bit)

## Prerequisites

### ROS 2 Jazzy Installation

Follow the official ROS 2 Jazzy installation and tutorials:

- [Installation — ROS 2 Documentation: Jazzy documentation](https://docs.ros.org/en/jazzy/Installation.html)
- [Tutorials - Jazzy documentation](https://docs.ros.org/en/jazzy/Tutorials.html)
- [Using turtlesim, ros2, and rqt — ROS 2 Documentation: Jazzy documentation](https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Introducing-Turtlesim/Introducing-Turtlesim.html)

### Setting Up Gazebo and TurtleBot3 Workspace

Follow these steps in order and make sure to complete every single step without skipping anything:

**IMPORTANT:** In the below links, make sure to change the ROS version to Jazzy at the top of the page.

1. [Quick Start Guide](https://emanual.robotis.com/docs/en/platform/turtlebot3/quick-start/)
2. [TurtleBot3 Simulation](https://emanual.robotis.com/docs/en/platform/turtlebot3/simulation/)
3. [SLAM Simulation](https://emanual.robotis.com/docs/en/platform/turtlebot3/slam_simulation/)
4. [Navigation Simulation - TurtleBot3](https://emanual.robotis.com/docs/en/platform/turtlebot3/nav_simulation/)

After completing the above setup, you should have a turtlebot workspace with these 4 directories inside the `src` directory:

```text
/home/akshat/turtlebot3_ws/src/DynamixelSDK
/home/akshat/turtlebot3_ws/src/turtlebot3
/home/akshat/turtlebot3_ws/src/turtlebot3_msgs
/home/akshat/turtlebot3_ws/src/turtlebot3_simulations
```

## RI ASSIGNMENT 1: Setup Instructions

### Method 1: Direct Installation (Recommended)

To directly run all 3 different navigation architectures in the 2 worlds:

1. Go into the `src` directory:

   ```bash
   cd ~/turtlebot3_ws/src
   ```

2. Clone the repository:

   ```bash
   git clone https://github.com/akshatparmar2634/TurtleBot3
   ```

### Method 2: Build From Scratch

#### Creating the Package

1. Navigate to the `src` folder and create the package:

   ```bash
   cd ~/turtlebot3_ws/src
   ros2 pkg create --build-type ament_python ri_nav_compare
   ```

This will create a basic package with all the necessary components:

```text
ri_nav_compare/
├── package.xml
├── setup.cfg
├── setup.py
├── resource/
│   └── ri_nav_compare
├── ri_nav_compare/             
│   └── __init__.py
└── test/
    ├── test_copyright.py
    ├── test_flake8.py
    └── test_pep257.py
```

#### Creating Required Files

Create 6 files (3 navigation python files + 3 launch files):

```bash
# Python module files
mkdir -p launch
touch ri_nav_compare/hybrid_nav.py
touch ri_nav_compare/reactive_nav.py
touch ri_nav_compare/spa_nav.py

# Launch files
touch launch/hybrid.launch.py
touch launch/reactive.launch.py
touch launch/spa.launch.py

# Create additional directories
mkdir -p config rviz
```

#### Update setup.py

Replace the contents of `setup.py` with:

```python
from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'ri_nav_compare'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Launch files
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        # Config files
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        # RViz files
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='your_name',
    maintainer_email='your_email@example.com',
    description='Navigation comparison package for different algorithms',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'hybrid_nav = ri_nav_compare.hybrid_nav:main',
            'reactive_nav = ri_nav_compare.reactive_nav:main',
            'spa_nav = ri_nav_compare.spa_nav:main',
        ],
    },
)
```

#### Update package.xml

Replace the contents of `package.xml` with:

```xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>ri_nav_compare</name>
  <version>0.0.0</version>
  <description>Navigation comparison package for different algorithms</description>
  <maintainer email="your_email@example.com">your_name</maintainer>
  <license>TODO: License declaration</license>

  <!-- Build dependencies -->
  <buildtool_depend>ament_cmake</buildtool_depend>
  
  <!-- Runtime dependencies -->
  <depend>rclpy</depend>
  <depend>std_msgs</depend>
  <depend>geometry_msgs</depend>
  <depend>sensor_msgs</depend>
  <depend>nav_msgs</depend>
  <depend>tf2</depend>
  <depend>tf2_ros</depend>
  <depend>tf2_geometry_msgs</depend>
  
  <!-- Navigation2 dependencies -->
  <depend>nav2_common</depend>
  <depend>nav2_msgs</depend>
  <depend>nav2_util</depend>
  <depend>nav2_lifecycle_manager</depend>
  <depend>nav2_bringup</depend>
  
  <!-- Additional navigation dependencies -->
  <depend>navigation2</depend>
  <depend>nav2_map_server</depend>
  <depend>nav2_amcl</depend>
  <depend>nav2_planner</depend>
  <depend>nav2_controller</depend>
  <depend>nav2_recoveries</depend>
  <depend>nav2_bt_navigator</depend>
  
  <!-- Visualization -->
  <depend>rviz2</depend>
  <depend>rviz_common</depend>
  <depend>visualization_msgs</depend>
  
  <!-- TurtleBot3 specific -->
  <depend>turtlebot3_msgs</depend>
  <depend>turtlebot3_navigation2</depend>
  
  <!-- Test dependencies -->
  <test_depend>ament_copyright</test_depend>
  <test_depend>ament_flake8</test_depend>
  <test_depend>ament_pep257</test_depend>
  <test_depend>python3-pytest</test_depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
```

#### World Paths

The simulation worlds are located at:

- **Corridor World:** `turtlebot3_ws/src/turtlebot3_simulations/turtlebot3_gazebo/worlds/turtlebot3_world.world`
- **Apartment World:** `turtlebot3_ws/src/turtlebot3_simulations/turtlebot3_gazebo/worlds/turtlebot3_house.world`

#### Implementation

1. Add the code for the 3 navigation architectures in their respective Python files:
   - `ri_nav_compare/hybrid_nav.py`
   - `ri_nav_compare/reactive_nav.py`
   - `ri_nav_compare/spa_nav.py`

2. Add the code for the Launch Files using this reference: `/home/akshat/turtlebot3_ws/src/turtlebot3/turtlebot3_navigation2/launch/navigation2.launch.py`
   This is the code that nav2 uses to launch RViz. Change the path names accordingly.

## Building the Package

```bash
# Navigate to workspace root
cd ~/turtlebot3_ws

# Build the package
colcon build --packages-select ri_nav_compare

# Source the workspace
source install/setup.bash
```

## Running the Package

### Setup Commands

```bash
cd ~/turtlebot3_ws
source install/setup.bash
```

### Example: Running SPA Architecture

#### Terminal 1: Start Gazebo Simulation

For **Corridor World:**

```bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py use_sim_time:=True
```

For **Apartment World:**

```bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_house.launch.py use_sim_time:=True
```

#### Terminal 2: Run RViz using the Launch File

For **Corridor World:**

```bash
export TURTLEBOT3_MODEL=burger
ros2 launch ri_nav_compare spa.launch.py use_sim_time:=True map:=$HOME/map.yaml
```

For **Apartment World:**

```bash
export TURTLEBOT3_MODEL=burger
ros2 launch ri_nav_compare spa.launch.py use_sim_time:=True map:=$HOME/house.yaml
```

**Note:** The `house.yaml` should be in the home directory, which is created by doing the teleop SLAM in the house world as described in the TurtleBot3 tutorials.

Once RViz has been launched, you need to do the 2D pose estimation like in the navigation tutorial.

#### Terminal 3: Run the Navigation Node

```bash
ros2 run ri_nav_compare spa_nav --ros-args -p goal_x:=4.0 -p goal_y:=1.0
```

Once the goal is reached, the metrics should be printed.

### Running Other Architectures

Replace `spa` with `hybrid` or `reactive` in the above commands to run the other navigation architectures:

- **Hybrid Navigation:** Use `hybrid.launch.py` and `hybrid_nav`
- **Reactive Navigation:** Use `reactive.launch.py` and `reactive_nav`

## Navigation Architectures

This package implements three different navigation approaches:

1. **SPA (Sensing-Planning-Acting):** Traditional sense-plan-act cycle with global path planning
2. **Reactive Navigation:** Behavior-based navigation using local sensor information
3. **Hybrid Navigation:** Combination of global planning and reactive behaviors

## Troubleshooting

- Ensure all TurtleBot3 packages are properly installed and sourced
- Verify that the map files (`map.yaml` and `house.yaml`) exist in your home directory
- Make sure to set the `TURTLEBOT3_MODEL` environment variable before launching
- Check that all dependencies listed in `package.xml` are installed
- If GPU drivers are not installed, Gazebo performance may be significantly impacted

## License

This project is licensed under [MIT License](LICENSE).
