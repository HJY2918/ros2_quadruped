## 概览

本项目设计了一个ROS2驱动包，用于与Go2机器人进行通信。该驱动包提供了对Go2机器人的基本控制功能，包括位置控制、速度控制、关节控制等。同时提供了一个局部规划期和nmpc控制器，nmpc控制器依赖Ipopt开源求解器。

# 依赖
- ROS2
- unitree_sdk
- IPOPT
- CasADi
- Eigen
- Pinocchio

# 使用方法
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
4. 启动腿控制器节点
```bash
. install/setup.bash
ros2 launch leg_controller leg_controller.launch.py
```
5. 使得机器人进入站立模式
```bash
ros2 run keyboard_input keyboard_input
```
启动遥控器之后，输入1：阻尼模式；输入2：坐下，再输入2：站立，站立状态下接收到上层规划消息后，进入READY行走状态。

6. 启动局部规划器节点（launch文件包含了遥控器节点的启动，后续打算分开）
```bash
ros2 launch local_planner local_planner.launch.py
```


# 数据采集
增加了数据采集模块，使用方法如下：
1. 启动ros2 bag record，记录话题数据 
“/leg_controller/grf_array”：地面作用力数据
“/leg_controller/robot_state_topic”：机器人状态数据
“/leg_controller/trajectry_robot_state”：期望状态数据

也可以记录全部数据：
```bash
ros2 bag record -a -o ./data/go2_data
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
修改commands/read_db3/read_db3.py文件中的.db3文件的路径，运行python3脚本
```bash
python3 ./read_db3/read_db3.py
```

# 功能
- commands为键盘和遥控器控制功能包
- quad_simulator/go2_description为Go2机器人描述功能包
- hardwares为宇树机器人的硬件接口包，基于hardware_interface
- quad_utils功能包包括基本的数学工具，函数时间计算工具，ros2消息处理工具，以及基于pinocchio开发的四足机器人的动力学和运动学库
- leg_controller包基于ros2_control开发，和ros2_hardware_interface桥接，包括卡尔曼滤波和逆动力学的腿控制器
- nmpc_controller通过MATLAB的CasADi工具自动微分生成模型，并通过C++的Ipopt求解器求解，实现基于nmpc的轨迹跟踪控制
- local_planner为局部规划期功能包，包含遥控器控制和用于接受全局轨迹的部分（这部分的上层功能包还没有开发）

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
- [Jiangyong Hu](https://github.com/HJY2918)，邮箱：jiangyong.hu@seu.edu.cn
