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
1. 编译驱动包
```bash
cd ~/quadruped_ws
colcon build
```
2. 启动仿真环境, 参考[unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco)
```bash
. /unitree_mujoco
```
3. 启动腿控制器节点
```bash
. install/setup.bash
ros2 launch leg_controller leg_controller.launch.py
```
4. 使得机器人进入站立模式
```bash
ros2 run keyboard_input keyboard_input
```
启动遥控器之后，输入1：阻尼模式；输入2：站立模式，输入3：坐下；

5. 启动局部规划器节点（launch文件包含了遥控器节点的启动，后续打算分开）
```bash
ros2 launch local_planner local_planner.launch.py
```
站立模式下启动local_planner可以进入MPC控制，目前这部分求解会失败，待完善...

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
