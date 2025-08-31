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
    "\n=============== Keyboard Teleop ===============\n"
    "Left stick (WASD)         Right stick (IJKL)\n"
    "\n"
    "     W                         I\n"
    "     ↑                         ↑\n"
    " A ← S → D                J ← K → L\n"
    "\n"
    "SPACE = stop,  [1-0] = commands,  Ctrl+C = quit\n"
    "==============================================\n");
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
            // 左摇杆
            case 'w': case 'W': dir_ly = +1; break;
            case 's': case 'S': dir_ly = -1; break;
            case 'd': case 'D': dir_lx = +1; break;
            case 'a': case 'A': dir_lx = -1; break;

            // 右摇杆
            case 'i': case 'I': dir_ry = +1; break;
            case 'k': case 'K': dir_ry = -1; break;
            case 'l': case 'L': dir_rx = +1; break;
            case 'j': case 'J': dir_rx = -1; break;

            // 空格：全停
            case ' ':
                inputs_.lx = inputs_.ly = inputs_.rx = inputs_.ry = 0.0f;
                dir_lx = dir_ly = dir_rx = dir_ry = 0;
                inputs_.command = 0;
                break;

            // 数字键命令
            case '1': inputs_.command = 1; break;
            case '2': inputs_.command = 2; break;
            case '3': inputs_.command = 3; break;
            case '4': inputs_.command = 4; break;
            case '5': inputs_.command = 5; break;
            case '6': inputs_.command = 6; break;
            case '7': inputs_.command = 7; break;
            case '8': inputs_.command = 8; break;
            case '9': inputs_.command = 9; break;
            case '0': inputs_.command = 10; break;

            default:
                break;
        }
    }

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

    // 如有变化或刚有键，发布
    const bool changed =
        saw_key ||
        inputs_.lx != prev_lx || inputs_.ly != prev_ly ||
        inputs_.rx != prev_rx || inputs_.ry != prev_ry ||
        inputs_.command != prev_cmd;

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
