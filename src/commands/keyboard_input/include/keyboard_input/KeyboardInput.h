#ifndef KEYBOARDINPUT_H
#define KEYBOARDINPUT_H
#include <rclcpp/rclcpp.hpp>
#include <quad_msgs/msg/inputs.hpp> // 话题通信msg，自动生成的头文件
#include <termios.h>
class KeyboardInput final : public rclcpp::Node {
public:
    KeyboardInput();

    ~KeyboardInput() override;

private:
    // -----------------自动发布控制指令-----------------
    enum class ControlMode { INVALID, MANUAL, AUTO_BENCHMARK };
    ControlMode current_mode_{ControlMode::INVALID};
    rclcpp::Time auto_start_time_;
    void run_auto_sequence(); // 新增：自动序列逻辑
    // -----------------------------------------------

    void timer_callback();     // 定时器回调
    static bool kbhit();       // 检查是否有键盘输入

    // 工具：夹取范围
    static inline float clampf(float v, float lo, float hi) {
        return v < lo ? lo : (v > hi ? hi : v);
    }

    quad_msgs::msg::Inputs inputs_;    // 话题消息
    rclcpp::Publisher<quad_msgs::msg::Inputs>::SharedPtr publisher_; // 话题发布者
    rclcpp::TimerBase::SharedPtr timer_;        // 定时器

    // 终端
    termios old_tio_{}, new_tio_{};
    bool have_old_tio_{false};

    // 轴方向“锁存”( -1 / 0 / +1 )：按下某键时设定，宽限期内持续生效
    int dir_lx{0}, dir_ly{0}, dir_rx{0}, dir_ry{0};
    rclcpp::Time last_key_time_;   // 最近一次收到方向键的时间

    double publish_period_ms_{10.0};  // 发布周期，默认 100Hz
    double axis_gain_{1.0};           // 轴值幅度，默认 ±1
    double sensitivity_left_{0.005};     // WASD 每步增量
    double sensitivity_right_{0.005};    // IJKL 每步增量
    double max_speed_left_{1.0};         // 左摇杆幅度上限
    double max_speed_right_{1.0};        // 右摇杆幅度上限
    double hold_grace_ms_{40.0};         // 宽限时间(松开后多长时间认定为“确实松开”)
};


#endif //KEYBOARDINPUT_H
