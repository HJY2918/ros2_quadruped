# Quadruped ROS 2 Control Framework (for Unitree Go2)

本项目是一个基于 ROS 2 设计的四足机器人（Unitree Go2）底层与上层控制框架。该驱动包不仅提供了对 Go2 机器人的基础控制接口（位置、速度、关节控制），还集成了一套完整的局部规划器（Local Planner）与基于非线性模型预测控制（NMPC）的先进轨迹跟踪控制器。

本项目中的 NMPC 求解依赖于 IPOPT 开源求解器与 CasADi 自动微分工具，并额外包含了我们在流形（Manifold）上开发的 MPC 算法。

## 📦 依赖项 (Dependencies)

在编译本项目之前，请确保您的系统已安装以下依赖：
* **ROS 2** (推荐 Humble 或 Iron)
* **unitree_sdk** (宇树官方 SDK)
* **IPOPT & CasADi** (用于 NMPC 非线性优化求解)
* **OSQP & OSQP-Eigen** (用于二次规划问题求解)
* **Eigen3** (矩阵运算)
* **Pinocchio** (刚体动力学与运动学库)

---

## 🛠️ 安装与编译 (Installation & Build)

### 1. 安装基础依赖
克隆本项目到您的 ROS 2 工作空间（如 `~/quadruped_ws/src`）后，安装基础依赖：
```bash
cd ~/quadruped_ws
rosdep install --from-paths src --ignore-src -r -y

```

### 2. 安装数学优化求解器 (IPOPT & OSQP)

若要使用 NMPC 和相关优化算法，必须编译安装 IPOPT 和 OSQP。请依次执行以下完整脚本：

<details>
<summary><b>点击展开: IPOPT 与 OSQP 完整安装脚本</b></summary>

```bash
# ---------------- 安装 IPOPT 及其依赖 ----------------
sudo apt-get install cppad gcc g++ gfortran git patch wget pkg-config liblapack-dev libmetis-dev libblas-dev 

mkdir ~/Ipopt && cd ~/Ipopt

# 1. 安装 ASL
git clone [https://github.com/coin-or-tools/ThirdParty-ASL.git](https://github.com/coin-or-tools/ThirdParty-ASL.git)
cd ThirdParty-ASL && sudo ./get.ASL && sudo ./configure && sudo make && sudo make install && cd ..

# 2. 安装 HSL
git clone [https://github.com/coin-or-tools/ThirdParty-HSL.git](https://github.com/coin-or-tools/ThirdParty-HSL.git)
cd ThirdParty-HSL
# 注意：请将源码包内 external/coinhsl 文件夹的内容复制到当前目录下再继续
sudo ./configure && sudo make && sudo make install && cd ..

# 3. 安装 Mumps
git clone [https://github.com/coin-or-tools/ThirdParty-Mumps.git](https://github.com/coin-or-tools/ThirdParty-Mumps.git)
cd ThirdParty-Mumps && sudo ./get.Mumps && sudo ./configure && sudo make && sudo make install && cd ..

# 4. 编译 IPOPT 本体
git clone [https://github.com/coin-or/Ipopt.git](https://github.com/coin-or/Ipopt.git)
cd Ipopt && mkdir build && cd build
sudo ../configure && sudo make && sudo make test && sudo make install

# 5. 完善环境链接 (若上述无报错则执行)
cd /usr/local/include
sudo cp coin-or coin -r
sudo ln -s /usr/local/lib/libcoinmumps.so.3 /usr/lib/libcoinmumps.so.3
sudo ln -s /usr/local/lib/libcoinhsl.so.2 /usr/lib/libcoinhsl.so.2
sudo ln -s /usr/local/lib/libipopt.so.3 /usr/lib/libipopt.so.3

# ---------------- 安装 OSQP & OSQP-Eigen ----------------
# 1. 安装 OSQP
cd ~/osqp
rm -rf build && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
sudo cmake --install build
sudo ldconfig  # 刷新动态库缓存

# 2. 安装 OSQP-Eigen
cd ~/osqp-eigen
rm -rf build && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
sudo cmake --install build
sudo ldconfig

```

</details>

### 3. 配置仿真或实物模式 (Sim vs. Real Robot)

本项目默认配置为仿真模式（依赖 [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco)）。
如果在**真实物理机器人**上运行，请在编译前修改 `hardwares` 包内对应 `.hpp` 文件中的网络接口配置：

```cpp
// 仿真环境配置 (默认)
std::string network_interface_ = "lo";
int domain_ = 1;

// 物理实物配置 (解除注释并覆盖上述内容)
// std::string network_interface_ = "eno1";
// int domain_ = 0;

bool show_foot_force_ = false;

```

### 4. 编译工作空间

```bash
cd ~/quadruped_ws
colcon build --symlink-install

```

---

## 🚀 运行指南 (Quick Start)

### 步骤 1：启动环境与底层控制器

如果使用仿真，请先在独立终端启动 `unitree_mujoco` 仿真环境。然后启动腿部控制器：

```bash
source install/setup.bash
ros2 launch leg_controller leg_controller.launch.py

```

### 步骤 2：启动键盘控制节点 (进入站立状态)

开启新终端，启动遥控/键盘输入节点：

```bash
source install/setup.bash
ros2 run keyboard_input keyboard_input

```

启动后，终端将显示如下操作界面。请按照 `[2]Sit ➔ [2]Stand` 的顺序让机器人站立。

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

> **💡 安全提示**：在任何状态下，按下键盘 `1` 键，机器人将立即切入阻尼模式（紧急停止趴下），按下键盘 `2`键，机器人将立即切入站立模式。

### 步骤 3：启动高层规划与控制

启动局部规划器节点：

```bash
ros2 launch local_planner local_planner.launch.py

```

此时，在键盘控制终端按下 `3`，机器人将进入 MPC 步态控制阶段（由 `local_planner` 提供参考轨迹）。
按下 `4` 可执行 `keyboard_input` 中预设的自动基准测试（Auto Benchmark）轨迹。

### (可选) 启动 RViz 可视化

```bash
ros2 launch rviz_interface rvizview.launch.py

```

---

## 📊 数据采集与可视化 (Data Pipeline)

本项目提供了完整的数据采集、解析与 MATLAB 可视化工具链。

### 1. 录制 ROS 2 Bag 数据

记录全部的动力学和状态话题：

```bash
ros2 bag record -a -o ./data/go2_data
```

*(或使用 `ros2 bag record -o ./data/go2_data /leg_controller/grf_array /leg_controller/robot_state_topic /leg_controller/trajectry_robot_state /local_planner/reference_state /local_planner/robot_plan /leg_controller/leg_command_array` 记录关键数据)*

**回放数据及 RViz 可视化：**

```bash
ros2 bag play ./data/go2_data
ros2 launch rviz_interface replay.launch.py  # 启动 robot_state_publisher 播报状态

```

### 2. 解析为 CSV 文件

修改 `read_db3/read_db3.py` 脚本中的 `.db3` 文件路径和输出目录，然后执行：

```bash
python3 ./read_db3/read_db3.py

```

### 3. MATLAB 绘图

前往 `output_csvs_sim_compare` 目录，这里包含了用于对比多种 MPC 算法（如轨迹跟踪、姿态误差、电机力矩等）的 MATLAB 绘图主程序。只需将解析好的 CSV 数据放入对应文件夹运行即可生成论文级图表。

---

## 📁 功能包架构 (Package Overview)

* **`commands`**: 键盘与遥控器输入指令解析包。
* **`quad_simulator/go2_description`**: Unitree Go2 的 URDF 与机器人描述文件。
* **`hardwares`**: 基于 `hardware_interface` 开发的宇树机器人底层硬件通讯桥梁。
* **`quad_utils`**: 基础数学库、计时工具、ROS 2 消息转换，以及基于 Pinocchio 封装的四足动力学/运动学核心库。
* **`leg_controller`**: 基于 `ros2_control` 开发的底层执行器。包含扩展卡尔曼滤波（EKF）状态估计与逆动力学腿部控制逻辑。
* **`local_planner`**: 局部规划器，负责接收遥控器或全局指令并生成预测时域内的平滑参考轨迹。
* **`nmpc_controller`**: 核心算法包。利用 CasADi 自动微分生成机器人的非线性模型，并通过 IPOPT 求解 NMPC 轨迹跟踪问题。
* **`mpc_controller`**: 包含本项目创新的 `manifoldmpc` 与基线 `RF-MPC` 算法代码。
> ⚠️ **注意**：目录下的 `Convexmpc` 仍在调试中，请勿在实物上运行以防发生意外。


* **`read_db3` & `output_csvs_sim_compare**`: 数据解析 Python 脚本与 MATLAB 绘图后处理工具链。

---

## 📅 开发计划 (TODO & Roadmap)

* [x] 基础站立与控制框架搭建
* [x] 全局规划器接口预留
* [x] 引入 WBC (Whole-Body Control) 优先零空间投影 (参考 `legged_control`)
* [x] 扩展卡尔曼滤波 (EKF) 状态估计算法集成
* [ ] 结合感知模块的复杂地形落足点优化

---

## 📚 参考文献与致谢 (Acknowledgments)

本项目在开发过程中，受到了以下优秀开源项目的启发与帮助，在此表示衷心感谢：

* [robomechanics/quad-sdk](https://github.com/robomechanics/quad-sdk)
* [legubiao/quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control)
* [ROAM-Lab-ND/CAFE-MPC](https://github.com/ROAM-Lab-ND/CAFE-MPC)
* [unitreerobotics/unitree_guide](https://github.com/unitreerobotics/unitree_guide)
* [Unitree-Go2-Robot/go2_robot](https://github.com/Unitree-Go2-Robot/go2_robot)
* [qiayuanl/legged_control](https://github.com/qiayuanl/legged_control)

---

## 👨‍💻 开发者 (Author)

* **Jiangyong Hu** * 📧 Email: jiangyong.hu@seu.edu.cn
* 🐙 GitHub: [HJY2918](https://github.com/HJY2918)


<!-- ## 概览

本项目设计了一个ROS2驱动包，用于与Go2机器人进行通信。该驱动包提供了对Go2机器人的基本控制功能，包括位置控制、速度控制、关节控制等。同时提供了一个局部规划期和nmpc控制器，nmpc控制器依赖Ipopt开源求解器。

# 依赖
- ROS2
- unitree_sdk
- IPOPT
- CasADi
- Eigen
- Pinocchio

# 使用和编译
安装依赖后，按照以下步骤使用：
1. 安装依赖
```bash
cd ~/quadruped_ws
rosdep install --from-paths src --ignore-src -r -y # 安装依赖
# 若使用IPOPT求解器，需要安装IPOPT和CasADi
# 安装IPOPT
sudo apt-get install cppad
sudo apt-get install gcc g++ gfortran git patch wget pkg-config liblapack-dev libmetis-dev libblas-dev 
mkdir ~/Ipopt
cd Ipopt
git clone https://github.com/coin-or-tools/ThirdParty-ASL.git
cd ThirdParty-ASL
sudo ./get.ASL
sudo ./configure
sudo make
sudo make install
cd ..
git clone https://github.com/coin-or-tools/ThirdParty-HSL.git
cd ThirdParty-HSL
# 先下载coinhsl文件(无需下载，已位于external/coinhsl,复制过去即可)
sudo ./configure
sudo make
sudo make install
cd ..
git clone https://github.com/coin-or-tools/ThirdParty-Mumps.git
cd ThirdParty-Mumps
sudo ./get.Mumps
sudo ./configure
sudo make
sudo make install
cd ..
git clone https://github.com/coin-or/Ipopt.git
cd Ipopt
mkdir build
cd build
sudo ../configure
sudo make
sudo make test
sudo make install
# 完善环境，若无报错则安装成功
cd /usr/local/include
sudo cp coin-or coin -r
sudo ln -s /usr/local/lib/libcoinmumps.so.3 /usr/lib/libcoinmumps.so.3
sudo ln -s /usr/local/lib/libcoinhsl.so.2 /usr/lib/libcoinhsl.so.2
sudo ln -s /usr/local/lib/libipopt.so.3 /usr/lib/libipopt.so.3

# 安装osqp
cd ~/osqp             # 进到 OSQP 源码根目录
rm -rf build
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
sudo cmake --install build
sudo ldconfig         # 刷新动态库缓存
# 安装osqp-eigen
cd ~/osqp-eigen       # 进到 OsqpEigen 源码根目录
rm -rf build
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
sudo cmake --install build
sudo ldconfig

```
2. 编译
```bash
colcon build --symlink-install
```
3. 启动仿真环境, 参考[unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco)
```bash
. /unitree_mujoco
```
实体机器人下，无需启动仿真模式，可将hardwares的.hpp文献中的如下代码修改，重新编译即可
```bash
// 仿真
std::string network_interface_ = "lo";
int domain_ = 1;
// // 实物
// std::string network_interface_ = "eno1";
// int domain_ = 0;
bool show_foot_force_ = false;
```

# 控制启动顺序
1. 启动腿控制器节点
```bash
. install/setup.bash
ros2 launch leg_controller leg_controller.launch.py
```
2. 使得机器人进入站立模式
```bash
ros2 run keyboard_input keyboard_input
```
启动遥控器之后，会出现操作说明如下。输入1：阻尼模式；输入2：坐下，再输入2：站立;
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


3. 启动局部规划器节点
```bash
ros2 launch local_planner local_planner.launch.py
```

4. 输入3进入MPC控制阶段，此时有local_planner中输出的参考和控制指令控制，按下4可以使用commands包中keyboard_input里预先设定的参考控制输入自动控制。注意：任何情况下都可以按1进入阻尼模式，作为紧急停止按钮。

5. 可选rviz可视化节点：
```bash
ros2 launch rviz_interface rvizview.launch.py
```

# 数据采集
增加了数据采集模块，使用方法如下：
1. 启动ros2 bag record，记录话题数据 
“/leg_controller/grf_array”：地面作用力数据
“/leg_controller/robot_state_topic”：机器人状态数据
“/leg_controller/trajectry_robot_state”：期望状态数据

也可以记录全部数据：
```bash
ros2 bag record -a -o ./data/(数据包名，如go2_data)
```
回放：
```bash
ros2 bag play ./data/go2_data
```
回放数据的rviz可视化（launch文件中启动了robot_state_publisher用于播报回放数据中的/joint_state）：
```bash
ros2 launch rviz_interface replay.launch.py
```

1. 解析.db3文件数据
修改commands/read_db3/read_db3.py文件中的.db3文件的路径，以及需要读取的数据包名，运行python3脚本，将数据包的数据写入.csv文件
```bash
python3 ./read_db3/read_db3.py
```

2. matlab绘图：
output_csvs_sim_compare中包含了一系列matlab绘图代码的主函数，以及转换后的csv数据。

# 功能
- commands为键盘和遥控器控制功能包
- quad_simulator/go2_description为Go2机器人描述功能包
- hardwares为宇树机器人的硬件接口包，基于hardware_interface
- quad_utils功能包包括基本的数学工具，函数时间计算工具，ros2消息处理工具，以及基于pinocchio开发的四足机器人的动力学和运动学库
- leg_controller包基于ros2_control开发，和ros2_hardware_interface桥接，包括卡尔曼滤波和逆动力学的腿控制器
- nmpc_controller通过MATLAB的CasADi工具自动微分生成模型，并通过C++的Ipopt求解器求解，实现基于nmpc的轨迹跟踪控制
- mpc_controller包含了我们的manifoldmpc和RF-MPC代码，Convexmpc有点问题，请不要运行。
- local_planner为局部规划期功能包，包含遥控器控制和用于接受全局轨迹的部分（这部分的上层功能包还没有开发）
- read_db3包含了python3的读取.db3文件的脚本
- output_csvs_sim_compare为数据解析和可视化功能包，包含matlab绘图代码

# TODO
- [x] 站立部分
- [x] 全局规划器
- [x] 参考[legged_control](https://github.com/qiayuanl/legged_control)引入wbc
- [x] 拓展卡尔曼滤波EKF
- [x] ... 

# 参考
本项目参考了以下项目：
- [qua-sdk](https://github.com/robomechanics/quad-sdk)
- [quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control)
- [CAFE-MPC](https://github.com/ROAM-Lab-ND/CAFE-MPC)
- [unitree_guide](https://github.com/unitreerobotics/unitree_guide)
- [go2_robot](https://github.com/Unitree-Go2-Robot/go2_robot)

# 开发者及其邮箱
- [Jiangyong Hu](https://github.com/HJY2918)，邮箱：jiangyong.hu@seu.edu.cn -->