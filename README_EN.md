Here is the professional English version of your README. It is fully translated, properly formatted, and ready to be directly copy-pasted into your `README_EN.md` or `README.md` file.

Just click the "Copy" button in the top right corner of the code block below:

```markdown
# Quadruped ROS 2 Control Framework (for Unitree Go2)

This project is a ROS 2-based low-level and high-level control framework for quadruped robots, specifically targeting the Unitree Go2. It provides fundamental control interfaces (position, velocity, and joint control) and integrates a complete Local Planner along with advanced trajectory tracking controllers based on Nonlinear Model Predictive Control (NMPC).

The NMPC solvers in this project rely on the IPOPT open-source solver and the CasADi automatic differentiation tool. Additionally, it features our customly developed Model Predictive Control algorithm on the Manifold (Manifold MPC).

## 📦 Dependencies

Before building the project, please ensure the following dependencies are installed on your system:
* **ROS 2** (Humble or Iron recommended)
* **unitree_sdk** (Official Unitree SDK)
* **IPOPT & CasADi** (For NMPC nonlinear optimization solving)
* **OSQP & OSQP-Eigen** (For Quadratic Programming solving)
* **Eigen3** (Matrix operations)
* **Pinocchio** (Rigid body dynamics and kinematics library)

---

## 🛠️ Installation & Build

### 1. Install Basic Dependencies
Clone this repository into your ROS 2 workspace (e.g., `~/quadruped_ws/src`), then install the basic dependencies:
```bash
cd ~/quadruped_ws
rosdep install --from-paths src --ignore-src -r -y

```

### 2. Install Mathematical Optimization Solvers (IPOPT & OSQP)

To utilize the NMPC and related optimization algorithms, you must compile and install IPOPT and OSQP. Please execute the following script sequentially:

<details>
<summary><b>Click to expand: Complete IPOPT & OSQP Installation Script</b></summary>

```bash
# ---------------- Install IPOPT and its dependencies ----------------
sudo apt-get install cppad gcc g++ gfortran git patch wget pkg-config liblapack-dev libmetis-dev libblas-dev 

mkdir ~/Ipopt && cd ~/Ipopt

# 1. Install ASL
git clone [https://github.com/coin-or-tools/ThirdParty-ASL.git](https://github.com/coin-or-tools/ThirdParty-ASL.git)
cd ThirdParty-ASL && sudo ./get.ASL && sudo ./configure && sudo make && sudo make install && cd ..

# 2. Install HSL
git clone [https://github.com/coin-or-tools/ThirdParty-HSL.git](https://github.com/coin-or-tools/ThirdParty-HSL.git)
cd ThirdParty-HSL
# NOTE: Please copy the contents of the 'external/coinhsl' folder (from the source code) into the current directory before continuing.
sudo ./configure && sudo make && sudo make install && cd ..

# 3. Install Mumps
git clone [https://github.com/coin-or-tools/ThirdParty-Mumps.git](https://github.com/coin-or-tools/ThirdParty-Mumps.git)
cd ThirdParty-Mumps && sudo ./get.Mumps && sudo ./configure && sudo make && sudo make install && cd ..

# 4. Compile IPOPT
git clone [https://github.com/coin-or/Ipopt.git](https://github.com/coin-or/Ipopt.git)
cd Ipopt && mkdir build && cd build
sudo ../configure && sudo make && sudo make test && sudo make install

# 5. Finalize environment links (Execute if there are no errors above)
cd /usr/local/include
sudo cp coin-or coin -r
sudo ln -s /usr/local/lib/libcoinmumps.so.3 /usr/lib/libcoinmumps.so.3
sudo ln -s /usr/local/lib/libcoinhsl.so.2 /usr/lib/libcoinhsl.so.2
sudo ln -s /usr/local/lib/libipopt.so.3 /usr/lib/libipopt.so.3

# ---------------- Install OSQP & OSQP-Eigen ----------------
# 1. Install OSQP
cd ~/osqp
rm -rf build && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
sudo cmake --install build
sudo ldconfig  # Refresh shared library cache

# 2. Install OSQP-Eigen
cd ~/osqp-eigen
rm -rf build && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
sudo cmake --install build
sudo ldconfig

```

</details>

### 3. Configure Sim vs. Real Robot Mode

This project is configured for the simulation environment by default (relying on [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco)).
If you are running this on a **physical robot**, you must modify the network interface configuration in the corresponding `.hpp` file within the `hardwares` package before compiling:

```cpp
// Simulation Configuration (Default)
std::string network_interface_ = "lo";
int domain_ = 1;

// Physical Robot Configuration (Uncomment and overwrite the above)
// std::string network_interface_ = "eno1";
// int domain_ = 0;

bool show_foot_force_ = false;

```

### 4. Build the Workspace

```bash
cd ~/quadruped_ws
colcon build --symlink-install

```

---

## 🚀 Quick Start

### Step 1: Launch Environment & Low-Level Controller

If using simulation, launch the `unitree_mujoco` simulation environment in a separate terminal first. Then, start the leg controller:

```bash
source install/setup.bash
ros2 launch leg_controller leg_controller.launch.py

```

### Step 2: Launch Keyboard Control Node (Enter Standing Mode)

Open a new terminal and launch the remote/keyboard input node:

```bash
source install/setup.bash
ros2 run keyboard_input keyboard_input

```

Upon launching, the terminal will display the following operation interface. Please follow the sequence `[2]Sit ➔ [2]Stand` to make the robot stand.

```text
┌──────────────────────────────────────────────────────┐
│                GO2 CONTROL INTERFACE                 │
├──────────────────────────┬───────────────────────────┤
│ [ OPERATION MODES ]      │ [ MANUAL CONTROL ]        │
│  1: INVALID / IDLE       │  WASD : Linear Velocity   │
│  2: SIT / STAND Toggle   │  IJKL : Angular Velocity  │
│  3: GAIT MODE (Walk)     │                           │
│  4: AUTO BENCHMARK* │ [ SYSTEM ]                │
│     (*Start from Mode 3) │  SPACE: EMERGENCY STOP    │
│                          │  CTRL+C: EXIT             │
├──────────────────────────┴───────────────────────────┤
│ TEST SEQUENCE:                                       │
│ [2]Sit ➔ [2]Stand ➔ [3]Gait ➔ [4]Auto ➔ [Back to 3]  │
└──────────────────────────────────────────────────────┘

```

> **💡 Safety Warning**: In any state, pressing the `1` key will immediately force the robot into Damping Mode (Emergency stop & drop).

### Step 3: Launch High-Level Planning & Control

Start the local planner node:

```bash
ros2 launch local_planner local_planner.launch.py

```

At this point, press `3` in the keyboard control terminal, and the robot will enter the MPC gait control phase (tracking the reference trajectory provided by `local_planner`).
Press `4` to execute the predefined Auto Benchmark trajectory embedded in `keyboard_input`.

### (Optional) RViz Visualization

```bash
ros2 launch rviz_interface rvizview.launch.py

```

---

## 📊 Data Pipeline & Visualization

This project provides a complete toolchain for data collection, parsing, and MATLAB visualization.

### 1. Record ROS 2 Bag Data

Record critical dynamics and state topics:

```bash
ros2 bag record -o ./data/go2_data /leg_controller/grf_array /leg_controller/robot_state_topic /leg_controller/trajectry_robot_state

```

*(Or use `ros2 bag record -a` to record all topics)*

**Data Playback and RViz Visualization:**

```bash
ros2 bag play ./data/go2_data
ros2 launch rviz_interface replay.launch.py  # Launches robot_state_publisher for playback

```

### 2. Parse into CSV Files

Modify the `.db3` file path and output directory in the `read_db3/read_db3.py` script, then execute:

```bash
python3 ./commands/read_db3/read_db3.py

```

### 3. MATLAB Plotting

Navigate to the `output_csvs_sim_compare` directory. This folder contains MATLAB main scripts designed for comparing various MPC algorithms (e.g., trajectory tracking, orientation error, motor effort). Simply place the parsed CSV data into the corresponding folders and run the scripts to generate paper-quality figures.

---

## 📁 Package Overview

* **`commands`**: Parses keyboard and remote controller input commands.
* **`quad_simulator/go2_description`**: URDF and robot description files for Unitree Go2.
* **`hardwares`**: Hardware communication bridge for Unitree robots, based on `hardware_interface`.
* **`quad_utils`**: Basic math libraries, timing tools, ROS 2 message conversions, and the core quadruped dynamics/kinematics library wrapped over Pinocchio.
* **`leg_controller`**: Low-level executor based on `ros2_control`. Contains Extended Kalman Filter (EKF) state estimation and inverse dynamics leg control logic.
* **`local_planner`**: Local planner responsible for receiving remote or global commands and generating smooth reference trajectories within the prediction horizon.
* **`nmpc_controller`**: Core algorithm package. Utilizes CasADi to generate the robot's nonlinear model via automatic differentiation, solving the NMPC trajectory tracking problem using IPOPT.
* **`mpc_controller`**: Contains the innovative `manifoldmpc` (Manifold MPC) and the baseline `RF-MPC` algorithm codes.
> ⚠️ **Warning**: The `Convexmpc` algorithm in this directory is currently under debugging. Do NOT run it on the physical robot to prevent accidents.


* **`read_db3` & `output_csvs_sim_compare**`: Python scripts for data parsing and the MATLAB post-processing plotting toolchain.

---

## 📅 TODO & Roadmap

* [x] Basic standing and control framework setup
* [x] Interface reservation for Global Planner
* [x] Introduction of WBC (Whole-Body Control) with strict null-space projection (referencing `legged_control`)
* [x] Integration of Extended Kalman Filter (EKF) for state estimation
* [ ] Integration of perception modules for foothold optimization on complex terrains

---

## 📚 Acknowledgments & References

During the development of this project, we were highly inspired and assisted by the following excellent open-source projects. We express our sincere gratitude:

* [robomechanics/quad-sdk](https://github.com/robomechanics/quad-sdk)
* [legubiao/quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control)
* [ROAM-Lab-ND/CAFE-MPC](https://github.com/ROAM-Lab-ND/CAFE-MPC)
* [unitreerobotics/unitree_guide](https://github.com/unitreerobotics/unitree_guide)
* [Unitree-Go2-Robot/go2_robot](https://github.com/Unitree-Go2-Robot/go2_robot)
* [qiayuanl/legged_control](https://github.com/qiayuanl/legged_control)

---

## 👨‍💻 Author

* **Jiangyong Hu** * 📧 Email: jiangyong.hu@seu.edu.cn
* 🐙 GitHub: [HJY2918](https://github.com/HJY2918)

Feel free to reach out via email or GitHub Issues to discuss academic topics or report bugs!

```

```