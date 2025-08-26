% Load the data
data = readtable('leg_controller_robot_state_topic.csv');  % 这里假设文件名为 leg_controller_robot_state_topic.csv

% ROS2 时间戳转换为相对时间（单位：秒）
timestamps = data.timestamp;
start_time = timestamps(1);  % 获取第一个时间戳
time_in_seconds = (timestamps - start_time) / 1e9;  % 转换为秒（ROS2 时间戳是纳秒）

% 提取位置和四元数数据
position_x = data.position_x;
position_y = data.position_y;
position_z = data.position_z;

orientation_x = data.orientation_x;
orientation_y = data.orientation_y;
orientation_z = data.orientation_z;
orientation_w = data.orientation_w;

% 计算四元数对应的滚转、俯仰、偏航角度（RPY）
% 使用MATLAB的quat2eul函数，将四元数转换为欧拉角（roll, pitch, yaw）
% 输入四元数格式为 [w, x, y, z]
quaternions = [orientation_w, orientation_x, orientation_y, orientation_z];
euler_angles = quat2eul(quaternions);  % 返回 [roll, pitch, yaw]，单位为弧度

roll = euler_angles(:, 1);   % 滚转角（roll）
pitch = euler_angles(:, 2);  % 俯仰角（pitch）
yaw = euler_angles(:, 3);    % 偏航角（yaw）

% 创建子图，绘制位置和方向数据
figure;

% 第一个子图：绘制位置数据
subplot(2, 1, 1);
plot(time_in_seconds, position_x, 'r', 'DisplayName', 'Position X'); hold on;
plot(time_in_seconds, position_y, 'g', 'DisplayName', 'Position Y'); hold on;
plot(time_in_seconds, position_z, 'b', 'DisplayName', 'Position Z'); hold off;
xlabel('Time [s]');
ylabel('Position [m]');
legend;
title('Position vs Time');
grid on;

% 第二个子图：绘制姿态数据（四元数转换为RPY角度）
subplot(2, 1, 2);
plot(time_in_seconds, rad2deg(roll), 'r', 'DisplayName', 'Roll [deg]'); hold on;
plot(time_in_seconds, rad2deg(pitch), 'g', 'DisplayName', 'Pitch [deg]'); hold on;
plot(time_in_seconds, rad2deg(yaw), 'b', 'DisplayName', 'Yaw [deg]'); hold off;
xlabel('Time [s]');
ylabel('Orientation [deg]');
legend;
title('Orientation (RPY) vs Time');
grid on;


% 在绘图代码后调用 fmtfig 来设置字体和线条样式
fmtfig(24, 5, 'Times');  % 例如：字体大小14，线宽2，字体为Times New Roman


