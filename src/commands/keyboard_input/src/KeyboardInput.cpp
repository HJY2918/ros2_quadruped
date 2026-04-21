#include <keyboard_input/KeyboardInput.h>

#include <unistd.h>
#include <sys/select.h>
#include <csignal>
#include <chrono>
#include <cmath>

using namespace std::chrono_literals;

// 构造函数：初始化节点、发布者、定时器和键盘输入设置
KeyboardInput::KeyboardInput() : Node("keyboard_input_node") {
    // 参数
    declare_parameter<double>("publish_period_ms", publish_period_ms_);
    declare_parameter<double>("sensitivity_left",  sensitivity_left_);
    declare_parameter<double>("sensitivity_right", sensitivity_right_);
    declare_parameter<double>("max_speed_left",    max_speed_left_);
    declare_parameter<double>("max_speed_right",   max_speed_right_);
    declare_parameter<double>("hold_grace_ms",     hold_grace_ms_);

    get_parameter("publish_period_ms", publish_period_ms_);
    get_parameter("sensitivity_left",  sensitivity_left_);
    get_parameter("sensitivity_right", sensitivity_right_);
    get_parameter("max_speed_left",    max_speed_left_);
    get_parameter("max_speed_right",   max_speed_right_);
    get_parameter("hold_grace_ms",     hold_grace_ms_);

    publisher_ = create_publisher<quad_msgs::msg::Inputs>("control_input", 10);

    // 配置终端：非阻塞、无回显
    tcgetattr(STDIN_FILENO, &old_tio_);
    have_old_tio_ = true;
    new_tio_ = old_tio_;
    new_tio_.c_lflag &= static_cast<unsigned>(~ICANON) & static_cast<unsigned>(~ECHO);
    new_tio_.c_cc[VMIN]  = 0;
    new_tio_.c_cc[VTIME] = 0;
    tcsetattr(STDIN_FILENO, TCSANOW, &new_tio_);

    // 定时器
    auto period = std::chrono::duration<double, std::milli>(publish_period_ms_);
    timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(period),
                               std::bind(&KeyboardInput::timer_callback, this));

    last_key_time_ = this->now();

    RCLCPP_INFO(get_logger(),
    "\n┌──────────────────────────────────────────────────────┐"
    "\n│                GO2 CONTROL INTERFACE                 │"
    "\n├──────────────────────────┬───────────────────────────┤"
    "\n│ [ OPERATION MODES ]      │ [ MANUAL CONTROL ]        │"
    "\n│  1: INVALID / IDLE       │  WASD : Linear Velocity   │"
    "\n│  2: SIT / STAND Toggle   │  IJKL : Angular Velocity  │"
    "\n│  3: GAIT MODE (Walk)     │                           │"
    "\n│  4: AUTO BENCHMARK* │ [ SYSTEM ]                │"
    "\n│     (*Start from Mode 3) │  SPACE: EMERGENCY STOP    │"
    "\n│                          │  CTRL+C: EXIT             │"
    "\n├──────────────────────────┴───────────────────────────┤"
    "\n│ TEST SEQUENCE:                                       │"
    "\n│ [2]Sit ➔ [2]Stand ➔ [3]Gait ➔ [4]Auto ➔ [Back to 3]  │"
    "\n└──────────────────────────────────────────────────────┘");
}

KeyboardInput::~KeyboardInput() {
    if (have_old_tio_) {
        tcsetattr(STDIN_FILENO, TCSANOW, &old_tio_);
    }
}

// 定时器回调函数，每100微秒调用一次
void KeyboardInput::timer_callback() {
    // 备份旧值，用于判断是否需要发布
    float prev_lx = inputs_.lx, prev_ly = inputs_.ly;
    float prev_rx = inputs_.rx, prev_ry = inputs_.ry;
    int   prev_cmd = inputs_.command;

    bool saw_key = false;

    // —— 读取本周期所有按键，更新“方向锁存”与命令 ——
    while (kbhit()) {
        int key = getchar();
        if (key == EOF) break;
        saw_key = true;

        switch (key) {
            case '3':
                current_mode_ = ControlMode::MANUAL; // 强制打断并退出自动模式
                inputs_.lx = inputs_.ly = inputs_.rx = inputs_.ry = 0.0f;
                dir_lx = dir_ly = dir_rx = dir_ry = 0;
                inputs_.command = 3;
                RCLCPP_INFO(get_logger(), ">>> Switching to MANUAL (Gait) mode!");
                break;

            case '4': 
                if (current_mode_ == ControlMode::MANUAL) {
                    current_mode_ = ControlMode::AUTO_BENCHMARK;
                    auto_start_time_ = this->now();
                    RCLCPP_INFO(get_logger(), ">>> Switching to AUTO BENCHMARK mode!");
                }
                inputs_.command = 4; 
                break;

            // 空格：全停 (保留 manual，但是把速度清零，command=0)
            case ' ':
                current_mode_ = ControlMode::MANUAL;
                inputs_.lx = inputs_.ly = inputs_.rx = inputs_.ry = 0.0f;
                dir_lx = dir_ly = dir_rx = dir_ry = 0;
                inputs_.command = 0;
                RCLCPP_INFO(get_logger(), ">>> EMERGENCY STOP (SPACE) TRIGGERED!");
                break;

            // 如果是手动模式，处理 WASD/IJKL 及其他数字键
            default:
                // 其他数字键命令 (2:Stand/Down, 3:Gait 等) 放到外部，在任意模式下均生效
                if (key >= '1' && key <= '9') {
                    current_mode_ = ControlMode::INVALID; // 强制打断并退出自动模式
                    inputs_.lx = inputs_.ly = inputs_.rx = inputs_.ry = 0.0f;
                    dir_lx = dir_ly = dir_rx = dir_ry = 0;
                    inputs_.command = key - '0';
                    RCLCPP_INFO(get_logger(), ">>> Command %c triggered, switching to INVALID control mode.", key);
                }
                else if (current_mode_ == ControlMode::MANUAL) {
                    // 左摇杆 (平移)
                    if (key == 'w' || key == 'W') dir_ly = +1;
                    else if (key == 's' || key == 'S') dir_ly = -1;
                    else if (key == 'd' || key == 'D') dir_lx = +1;
                    else if (key == 'a' || key == 'A') dir_lx = -1;
                    // 右摇杆 (旋转/姿态)
                    else if (key == 'i' || key == 'I') dir_ry = +1;
                    else if (key == 'k' || key == 'K') dir_ry = -1;
                    else if (key == 'l' || key == 'L') dir_rx = +1;
                    else if (key == 'j' || key == 'J') dir_rx = -1;
                }
                break;
        }
    }

    // 3. 根据当前模式更新控制量
    if (current_mode_ == ControlMode::AUTO_BENCHMARK) {
        // --- 自动模式：基于时间轴执行预设指令 ---
        double t = (this->now() - auto_start_time_).seconds();
        
        // 重置轴值，由序列重新定义
        inputs_.lx = 0.0f; inputs_.ly = 0.0f; 
        inputs_.rx = 0.0f; inputs_.ry = 0.0f;
        // inputs_.command = 4; // 持续发布自动测试对应的 command 信号
        
        // if (t < 1.0) {
        // // 保持原地不动，可以用来记录静止漂移
        // } else if (t < 6.0) {
        //     // 阶段1：长距离直线巡航 (0-6s)
        //     // 测试稳态下的速度跟踪精度和俯仰角控制
        //     inputs_.ly = 0.5f; // 0.5m/s 前进
        //     RCLCPP_INFO_ONCE(get_logger(), ">>> AUTO: Straight Cruise (0-6s)");
        // } else if (t < 16.0) {
        //     // 阶段2：长时动态绕圈 (6-16s)
        //     // 同时给定前进速度和偏航角速度，形成一个圆周轨迹
        //     // 这是 MPC 鲁棒性对比的关键：观察在向心力作用下身体的侧倾和轨迹偏离
        //     inputs_.ly = 0.4f; // 前进速度
        //     inputs_.rx = 0.3f; // 偏航角速度 (rad/s)
        //     RCLCPP_INFO_ONCE(get_logger(), ">>> AUTO: Dynamic Circling (6-16s)");
        // } 

        // const float MAX_VEL = 1.0f; 
        // const float T_PERIOD = 8.0f; // 8秒走完一个循环

        // if (t < 1.0) {
        //     inputs_.ly = 0.0f; inputs_.lx = 0.0f; inputs_.rx = 0.0f;
        // } else if (t < 25.0) {
        //     float phase = 2.0f * M_PI * (t - 1.0f) / T_PERIOD;
        //     float scale = 0.5f + 0.5f * (t - 1.0f) / 24.0f; // 速度渐增

        //     // 1. 线速度：依然保持菱形/圆形的平移趋势
        //     inputs_.ly = MAX_VEL * scale * cosf(phase);
        //     inputs_.lx = MAX_VEL * scale * sinf(phase);

        //     // 2. 角速度（核心修改）：让机头始终朝向运动方向
        //     // 使用 cos 的导数项，使机器人在变向最剧烈时转向最快
        //     inputs_.rx = 0.6f * scale * cosf(phase + M_PI/4.0f); 

        //     RCLCPP_INFO_ONCE(get_logger(), ">>> HYBRID TRAJECTORY: Turning + Ramping");
        // } 
        // else {
        //     inputs_.ly = 0.0f;
        //     inputs_.rx = 0.0f;
        //     current_mode_ = ControlMode::MANUAL;
        // }


        // // -----------------------------穿越障碍的速度指令-----------------------------
        // const float MAX_VEL_FWD = 0.4f;  // 穿越障碍的速度指令，最大直线速度 (0.4 m/s)
        // // 默认清空侧向和俯仰速度
        // inputs_.lx = 0.0f; 
        // inputs_.ry = 0.0f; 

        // if (t < 1.0f) {
        //     // 0 - 1s: 保持静止
        //     inputs_.ly = 0.0f;
        //     inputs_.rx = 0.0f;
        //     RCLCPP_INFO_ONCE(get_logger(), ">>> BENCHMARK: 0-1s IDLE");
        // } 
        // else if (t < 3.0f) {
        //     // 1 - 3s: 匀加速到 0.4 m/s
        //     // 用时 2s, 线性插值
        //     inputs_.ly = MAX_VEL_FWD * (t - 1.0f) / 2.0f;
        //     inputs_.rx = 0.0f;
        //     RCLCPP_INFO_ONCE(get_logger(), ">>> BENCHMARK: 1-3s LINEAR ACCEL");
        // } 
        // else if (t < 7.0f) {
        //     // 3 - 7s: 维持 0.4 m/s 巡航
        //     inputs_.ly = MAX_VEL_FWD;
        //     inputs_.rx = 0.0f;
        //     RCLCPP_INFO_ONCE(get_logger(), ">>> BENCHMARK: 3-7s LINEAR CRUISE");
        // } 
        // else if (t < 9.0f) {
        //     // 7 - 9s: 匀减速到 0
        //     // 用时 2s, 倒序插值
        //     inputs_.ly = MAX_VEL_FWD * (1.0f - (t - 7.0f) / 2.0f);
        //     inputs_.rx = 0.0f;
        //     RCLCPP_INFO_ONCE(get_logger(), ">>> BENCHMARK: 7-9s LINEAR DECEL");
        // } 
        // else {
        //     // > 9.0s: 彻底停止，退出基准测试模式
        //     inputs_.ly = 0.0f;
        //     inputs_.lx = 0.0f;
        //     inputs_.rx = 0.0f;
        //     current_mode_ = ControlMode::MANUAL;
        //     RCLCPP_INFO(get_logger(), ">>> BENCHMARK: FINISHED! Returning to MANUAL.");
        // }


        
        
        // ----------------------------Trot步态测试-------------------------------
        const float MAX_VEL_FWD = 1.0f;  // 第一阶段最大直线速度 (1.0 m/s)
        const float MAX_VEL_TURN = 0.5f; // 第二阶段转弯时的线速度 (0.3 m/s)
        const float MAX_YAW_RATE = 0.25f; // 最大转向角速度 (0.5 rad/s)

        // 默认清空侧向和俯仰速度
        inputs_.lx = 0.0f; 
        inputs_.ry = 0.0f; 

        if (t < 1.0f) {
            // 0 - 1s: 保持静止
            inputs_.ly = 0.0f;
            inputs_.rx = 0.0f;
            RCLCPP_INFO_ONCE(get_logger(), ">>> BENCHMARK: 0-1s IDLE");
        } 
        else if (t < 4.0f) {
            // 1 - 4s: 匀加速到 1.0 m/s
            // 用时 3s, 线性插值
            inputs_.ly = MAX_VEL_FWD * (t - 1.0f) / 3.0f;
            inputs_.rx = 0.0f;
            RCLCPP_INFO_ONCE(get_logger(), ">>> BENCHMARK: 1-4s LINEAR ACCEL");
        } 
        else if (t < 6.0f) {
            // 4 - 6s: 维持 1.0 m/s 巡航
            inputs_.ly = MAX_VEL_FWD;
            inputs_.rx = 0.0f;
            RCLCPP_INFO_ONCE(get_logger(), ">>> BENCHMARK: 4-6s LINEAR CRUISE");
        } 
        else if (t < 9.0f) {
            // 6 - 9s: 匀减速到 0
            // 用时 3s, 倒序插值
            inputs_.ly = MAX_VEL_FWD * (1.0f - (t - 6.0f) / 3.0f);
            inputs_.rx = 0.0f;
            RCLCPP_INFO_ONCE(get_logger(), ">>> BENCHMARK: 6-9s LINEAR DECEL");
        } 
        else if (t < 11.0f) {
            // 9 - 11s: 保持静止为 0
            inputs_.ly = 0.0f;
            inputs_.rx = 0.0f;
            RCLCPP_INFO_ONCE(get_logger(), ">>> BENCHMARK: 9-11s REST");
        } 
        else if (t < 24.0f) {
            // -----------------------------------------------------------
            // 11 - 24s 复合机动阶段 (线速度变化 + 偏航角正弦变化)
            // -----------------------------------------------------------
            
            // 角速度正弦波：11s开始，24s结束，跨度为13秒。
            // 周期 T_yaw = 13.0s，刚好在 t=24s 时相位达到 2*PI，平滑归零。
            float yaw_phase = 2.0f * M_PI * (t - 11.0f) / 13.0f;
            inputs_.rx = MAX_YAW_RATE * sinf(yaw_phase);

            if (t < 15.0f) {
                // 11 - 15s: 线速度匀加速到 0.6 m/s
                inputs_.ly = MAX_VEL_TURN * (t - 11.0f) / 4.0f;
                RCLCPP_INFO_ONCE(get_logger(), ">>> BENCHMARK: 11-15s TURN ACCEL");
            } 
            else if (t < 21.0f) {
                // 15 - 21s: 维持线速度 0.6 m/s
                inputs_.ly = MAX_VEL_TURN;
                RCLCPP_INFO_ONCE(get_logger(), ">>> BENCHMARK: 15-21s TURN CRUISE");
            } 
            else { // 21.0 <= t < 24.0
                // 21 - 24s: 线速度匀减速到 0
                inputs_.ly = MAX_VEL_TURN * (1.0f - (t - 21.0f) / 3.0f);
                RCLCPP_INFO_ONCE(get_logger(), ">>> BENCHMARK: 21-24s TURN DECEL");
            }
        } 
        else {
            // > 24s: 彻底停止，退出基准测试模式
            inputs_.ly = 0.0f;
            inputs_.lx = 0.0f;
            inputs_.rx = 0.0f;
            current_mode_ = ControlMode::MANUAL;
            RCLCPP_INFO(get_logger(), ">>> BENCHMARK: FINISHED! Returning to MANUAL.");
        }
        

        // // ----------------------------菱形平移轨迹测试-------------------------------
        // const float V_DIAG = 0.4f; // 降低对角线方向 XY 轴分量速度至更加安全的 0.4 m/s

        // // 局部辅助函数：生成梯形速度缩放因子 (0 -> 1 -> 0)
        // // 每段持续 4s：0-1s加速，1-3s匀速，3-4s减速
        // auto get_scale = [](float t_phase) {
        //     if (t_phase < 1.0f) return t_phase;              // 加速段
        //     if (t_phase < 3.0f) return 1.0f;                 // 匀速段
        //     return std::max(0.0f, 4.0f - t_phase);           // 减速段
        // };

        // // 默认清空所有输入
        // inputs_.lx = 0.0f; 
        // inputs_.ly = 0.0f; 
        // inputs_.rx = 0.0f; 
        // inputs_.ry = 0.0f; 

        // if (t < 1.0f) {
        //     // 0 - 1s: 保持静止热身
        //     RCLCPP_INFO_ONCE(get_logger(), ">>> BENCHMARK: 0-1s IDLE");
        // } 
        // else if (t < 5.0f) {
        //     // 1 - 5s: 右前方45° (+lx, +ly)
        //     float scale = get_scale(t - 1.0f);
        //     inputs_.lx = V_DIAG * scale;
        //     inputs_.ly = V_DIAG * scale;
        //     RCLCPP_INFO_ONCE(get_logger(), ">>> BENCHMARK: 1-5s FORWARD-RIGHT");
        // } 
        // else if (t < 9.0f) {
        //     // 5 - 9s: 左前方45° (-lx, +ly)
        //     float scale = get_scale(t - 5.0f);
        //     inputs_.lx = -V_DIAG * scale;
        //     inputs_.ly = V_DIAG * scale;
        //     RCLCPP_INFO_ONCE(get_logger(), ">>> BENCHMARK: 5-9s FORWARD-LEFT");
        // } 
        // else if (t < 13.0f) {
        //     // 9 - 13s: 左后方45° (-lx, -ly)
        //     float scale = get_scale(t - 9.0f);
        //     inputs_.lx = -V_DIAG * scale;
        //     inputs_.ly = -V_DIAG * scale;
        //     RCLCPP_INFO_ONCE(get_logger(), ">>> BENCHMARK: 9-13s BACKWARD-LEFT");
        // } 
        // else if (t < 17.0f) {
        //     // 13 - 17s: 右后方45° (+lx, -ly)
        //     float scale = get_scale(t - 13.0f);
        //     inputs_.lx = V_DIAG * scale;
        //     inputs_.ly = -V_DIAG * scale;
        //     RCLCPP_INFO_ONCE(get_logger(), ">>> BENCHMARK: 13-17s BACKWARD-RIGHT");
        // } 
        // else {
        //     // > 17s: 彻底停止，退出基准测试模式
        //     current_mode_ = ControlMode::MANUAL;
        //     RCLCPP_INFO(get_logger(), ">>> BENCHMARK: FINISHED! Returning to MANUAL.");
        // }
      
    } else if (current_mode_ == ControlMode::MANUAL)
    {
        // --- 手动模式：执行原有的平滑累加逻辑 ---
        // 记录最近一次看到方向键的时间（有任何方向键才刷新）
        if (saw_key) {
            last_key_time_ = this->now();
        }

        // —— 是否仍处于“按住的宽限期” ——（用来桥接系统按键重发的间隔）
        const double since_ms = (this->now() - last_key_time_).nanoseconds() / 1e6;
        const bool active_hold = (dir_lx || dir_ly || dir_rx || dir_ry) &&
                                (since_ms <= hold_grace_ms_);

        if (active_hold) {
            // 在宽限内：每周期按步长累加，并做限幅
            // 左摇杆
            inputs_.lx = clampf(prev_lx + static_cast<float>(dir_lx) * static_cast<float>(sensitivity_left_),
                                -static_cast<float>(max_speed_left_),
                                +static_cast<float>(max_speed_left_));
            inputs_.ly = clampf(prev_ly + static_cast<float>(dir_ly) * static_cast<float>(sensitivity_left_),
                                -static_cast<float>(max_speed_left_),
                                +static_cast<float>(max_speed_left_));
            // 右摇杆
            inputs_.rx = clampf(prev_rx + static_cast<float>(dir_rx) * static_cast<float>(sensitivity_right_),
                                -static_cast<float>(max_speed_right_),
                                +static_cast<float>(max_speed_right_));
            inputs_.ry = clampf(prev_ry + static_cast<float>(dir_ry) * static_cast<float>(sensitivity_right_),
                                -static_cast<float>(max_speed_right_),
                                +static_cast<float>(max_speed_right_));
        } else {
            // 超过宽限：认为已经松开，清方向 & 轴值=0
            dir_lx = dir_ly = dir_rx = dir_ry = 0;
            inputs_.lx = inputs_.ly = inputs_.rx = inputs_.ry = 0.0f;
        }

    } else{
        // 其他模式：保持指令不变，或根据需要设置特定指令
        dir_lx = dir_ly = dir_rx = dir_ry = 0;
        inputs_.lx = inputs_.ly = inputs_.rx = inputs_.ry = 0.0f;
    }

    

    // 如有变化或刚有键，发布
    const bool changed =
        saw_key ||
        inputs_.lx != prev_lx || inputs_.ly != prev_ly ||
        inputs_.rx != prev_rx || inputs_.ry != prev_ry ||
        inputs_.command != prev_cmd ||
        current_mode_ == ControlMode::AUTO_BENCHMARK; // 自动模式下建议持续发布以保证频率稳定性;

    if (changed) {
        publisher_->publish(inputs_);
    }
}

// 检测是否有键盘输入
bool KeyboardInput::kbhit() {
    timeval tv = {0L, 0L};  // 定义一个0秒的超时时间
    fd_set fds;  // 定义文件描述符集合
    FD_ZERO(&fds);  // 清空集合
    FD_SET(STDIN_FILENO, &fds);  // 将标准输入加入集合
    return select(STDIN_FILENO + 1, &fds, NULL, NULL, &tv);  // 检查标准输入是否有数据
}

// 主函数，初始化ROS2节点并启动控制器
int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);  // 初始化ROS2
    auto node = std::make_shared<KeyboardInput>();  // 创建节点对象
    spin(node);  // 启动节点
    rclcpp::shutdown();  // ROS2关闭
    return 0;
}
