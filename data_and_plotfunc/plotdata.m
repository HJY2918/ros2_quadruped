% 定义数据文件夹路径
% data_folder = './manifoldmpc_sim/';
% data_folder = './nmpc_sim/';
data_folder = './manifoldmpc_sim2/';
% 定义时间区间
start_time_interval = 8;  % 设置起始时间（单位：秒）
end_time_interval = 12;    % 设置结束时间（单位：秒）

% 加载数据
data = readtable(fullfile(data_folder, 'leg_controller_robot_state_topic.csv'));  % 加载 leg_controller_robot_state_topic.csv
traj_data = readtable(fullfile(data_folder, 'local_planner_reference_state.csv'));  % 加载参考轨迹数据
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

velocity_x = data.velocity_x;
velocity_y = data.velocity_y;
velocity_z = data.velocity_z;

omega_x = data.omega_x;
omega_y = data.omega_y;
omega_z = data.omega_z;

% 计算四元数对应的滚转、俯仰、偏航角度（RPY）
% 使用MATLAB的quat2eul函数，将四元数转换为欧拉角（roll, pitch, yaw）
% 输入四元数格式为 [w, x, y, z]
quaternions = [orientation_w, orientation_x, orientation_y, orientation_z];
euler_angles = quat2eul(quaternions);  % 返回 [roll, pitch, yaw]，单位为弧度

roll = euler_angles(:, 3);   % 偏航角（yaw） z
pitch = euler_angles(:, 2);  % 俯仰角（pitch）y
yaw = euler_angles(:, 1);    % 滚转角（roll）x

% 提取参考轨迹数据
traj_timestamps = traj_data.timestamp;  % 参考轨迹时间戳
traj_time_in_seconds = (traj_timestamps - start_time) / 1e9;  % 转换为秒

% 提取参考轨迹数据
traj_position_x = traj_data.position_d_x;
traj_position_y = traj_data.position_d_y;
traj_position_z = traj_data.position_d_z;

% 提取参考轨迹的姿态数据
traj_orientation_w = traj_data.orientation_d_w;
traj_orientation_x = traj_data.orientation_d_x;
traj_orientation_y = traj_data.orientation_d_y;
traj_orientation_z = traj_data.orientation_d_z;

velocity_d_x = traj_data.velocity_d_x;
velocity_d_y = traj_data.velocity_d_y;
velocity_d_z = traj_data.velocity_d_z;

omega_d_x = traj_data.omega_d_x;
omega_d_y = traj_data.omega_d_y;
omega_d_z = traj_data.omega_d_z;

% 计算参考轨迹四元数对应的滚转、俯仰、偏航角度（RPY）
traj_quaternions = [traj_orientation_w, traj_orientation_x, traj_orientation_y, traj_orientation_z];
traj_euler_angles = quat2eul(traj_quaternions);  % 返回 [roll, pitch, yaw]，单位为弧度


traj_roll = traj_euler_angles(:, 3);   
traj_pitch = traj_euler_angles(:, 2);  
traj_yaw = traj_euler_angles(:, 1);    

% 使用线性插值对参考轨迹进行时间对齐
traj_position_x_interp = interp1(traj_time_in_seconds, traj_position_x, time_in_seconds, 'linear', 'extrap');
traj_position_y_interp = interp1(traj_time_in_seconds, traj_position_y, time_in_seconds, 'linear', 'extrap');
traj_position_z_interp = interp1(traj_time_in_seconds, traj_position_z, time_in_seconds, 'linear', 'extrap');

traj_roll_interp = interp1(traj_time_in_seconds, traj_roll, time_in_seconds, 'linear', 'extrap');
traj_pitch_interp = interp1(traj_time_in_seconds, traj_pitch, time_in_seconds, 'linear', 'extrap');
traj_yaw_interp = interp1(traj_time_in_seconds, traj_yaw, time_in_seconds, 'linear', 'extrap');

traj_velocity_x_interp = interp1(traj_time_in_seconds, velocity_d_x, time_in_seconds, 'linear', 'extrap');
traj_velocity_y_interp = interp1(traj_time_in_seconds, velocity_d_y, time_in_seconds, 'linear', 'extrap');
traj_velocity_z_interp = interp1(traj_time_in_seconds, velocity_d_z, time_in_seconds, 'linear', 'extrap');

traj_omega_x_interp = interp1(traj_time_in_seconds, omega_d_x, time_in_seconds, 'linear', 'extrap');
traj_omega_y_interp = interp1(traj_time_in_seconds, omega_d_y, time_in_seconds, 'linear', 'extrap');
traj_omega_z_interp = interp1(traj_time_in_seconds, omega_d_z, time_in_seconds, 'linear', 'extrap');

force_data = readtable(fullfile(data_folder, 'leg_controller_grf_array.csv'));

% 提取参考轨迹数据
grf_timestamps = force_data.timestamp;  % 参考轨迹时间戳
grf_time_in_seconds = (grf_timestamps - start_time) / 1e9;  % 转换为秒

grf_0_x = force_data.grf_0_x;
grf_0_y = force_data.grf_0_y;
grf_0_z = force_data.grf_0_z;

grf_1_x = force_data.grf_1_x;
grf_1_y = force_data.grf_1_y;
grf_1_z = force_data.grf_1_z;

grf_2_x = force_data.grf_2_x;
grf_2_y = force_data.grf_2_y;
grf_2_z = force_data.grf_2_z;

grf_3_x = force_data.grf_3_x;
grf_3_y = force_data.grf_3_y;
grf_3_z = force_data.grf_3_z;

grf_0_x_interp = interp1(grf_time_in_seconds, grf_0_x, time_in_seconds, 'linear');
grf_0_y_interp = interp1(grf_time_in_seconds, grf_0_y, time_in_seconds, 'linear');
grf_0_z_interp = interp1(grf_time_in_seconds, grf_0_z, time_in_seconds, 'linear');

grf_1_x_interp = interp1(grf_time_in_seconds, grf_1_x, time_in_seconds, 'linear');
grf_1_y_interp = interp1(grf_time_in_seconds, grf_1_y, time_in_seconds, 'linear');
grf_1_z_interp = interp1(grf_time_in_seconds, grf_1_z, time_in_seconds, 'linear');

grf_2_x_interp = interp1(grf_time_in_seconds, grf_2_x, time_in_seconds, 'linear');
grf_2_y_interp = interp1(grf_time_in_seconds, grf_2_y, time_in_seconds, 'linear');
grf_2_z_interp = interp1(grf_time_in_seconds, grf_2_z, time_in_seconds, 'linear');

grf_3_x_interp = interp1(grf_time_in_seconds, grf_3_x, time_in_seconds, 'linear');
grf_3_y_interp = interp1(grf_time_in_seconds, grf_3_y, time_in_seconds, 'linear');
grf_3_z_interp = interp1(grf_time_in_seconds, grf_3_z, time_in_seconds, 'linear');

% 创建子图，绘制位置和方向数据
figure;
% 第一个子图：绘制位置数据
subplot(2, 1, 1);
plot(time_in_seconds, position_x, 'r', 'DisplayName', '$p_x$'); hold on;
plot(time_in_seconds, position_y, 'g', 'DisplayName', '$p_y$'); hold on;
plot(time_in_seconds, position_z, 'b', 'DisplayName', '$p_z$'); hold on;
% 绘制参考轨迹（虚线）
% plot(time_in_seconds, traj_position_x_interp, 'r--', 'DisplayName', '$p_{x}^{d}$'); hold on;
% plot(time_in_seconds, traj_position_y_interp, 'g--', 'DisplayName', '$p_{y}^{d}$'); hold on;
plot(time_in_seconds, traj_position_z_interp, 'b--', 'DisplayName', '$p_{z}^{d}$'); hold off;
xlabel('Time [s]');
ylabel('Position [m]');
legend('Interpreter','latex','Location','eastoutside');  % 放在图右边
% legend('Interpreter', 'latex');
% title('Position');
grid on;

% 第二个子图：绘制姿态数据（四元数转换为RPY角度）
subplot(2, 1, 2);
plot(time_in_seconds, roll, 'r', 'DisplayName', '$\phi$'); hold on;
plot(time_in_seconds, pitch, 'g', 'DisplayName', '$\theta$'); hold on;
plot(time_in_seconds, yaw, 'b', 'DisplayName', '$\psi$'); hold on;
% 绘制参考轨迹（虚线）
plot(time_in_seconds, traj_roll_interp, 'r--', 'DisplayName', '$\phi^{d}$'); hold on;
plot(time_in_seconds, traj_pitch_interp, 'g--', 'DisplayName', '$\theta^{d}$'); hold off;
% plot(time_in_seconds, traj_yaw_interp, 'b--', 'DisplayName', '$\psi^{d}$'); hold off;
xlabel('Time [s]');
ylabel('Orientation [rad]');
legend('Interpreter','latex','Location','eastoutside');  % 放在图右边
% legend('Interpreter', 'latex');
% title('Orientation');
grid on;
fmtfig(20, 1, 'Times');  % 例如：字体大小14，线宽2，字体为Times New Roman

figure;
subplot(2,1,1)
plot(time_in_seconds,velocity_x,'r','DisplayName','$v_x$'); hold on;
plot(time_in_seconds,velocity_y,'g','DisplayName','$v_y$'); hold on;
%plot(time_in_seconds,velocity_z,'b','DisplayName','$v_z$'); hold on;

% 绘制参考轨迹（虚线）
plot(time_in_seconds, traj_velocity_x_interp, 'r--', 'DisplayName', '$v_{x}^{d}$'); hold on;
plot(time_in_seconds, traj_velocity_y_interp, 'g--', 'DisplayName', '$v_{y}^{d}$'); hold off;
% plot(time_in_seconds, traj_velocity_z_interp, 'b--', 'DisplayName', '$v_{z}^{d}$'); hold off;
xlabel('Time [s]');
ylabel('Velocity [m/s]');
legend('Interpreter','latex','Location','eastoutside');  % 放在图右边
% legend('Interpreter', 'latex');
% title('Velocity');
grid on;

subplot(2,1,2)
plot(time_in_seconds,omega_x,'r','DisplayName','$\omega_x$'); hold on;
plot(time_in_seconds,omega_y,'g','DisplayName','$\omega_y$'); hold on;
plot(time_in_seconds,omega_z,'b','DisplayName','$\omega_z$'); hold on;

% 绘制参考轨迹（虚线）
plot(time_in_seconds, traj_omega_x_interp, 'r--', 'DisplayName', '$\omega_{x}^{d}$'); hold on;
plot(time_in_seconds, traj_omega_y_interp, 'g--', 'DisplayName', '$\omega_{y}^{d}$'); hold on;
plot(time_in_seconds, traj_omega_z_interp, 'b--', 'DisplayName', '$\omega_{z}^{d}$'); hold off;
xlabel('Time [s]');
ylabel('Angular Velocity [rad/s]');
legend('Interpreter','latex','Location','eastoutside');  % 放在图右边
% legend('Interpreter', 'latex');
% title('Angular Velocity');
grid on;

fmtfig(20, 1, 'Times');  % 例如：字体大小14，线宽2，字体为Times New Roman

figure;
plot(time_in_seconds, grf_0_z_interp, 'r', 'DisplayName', '$F_{0z}$'); hold on;
plot(time_in_seconds, grf_1_z_interp, 'g', 'DisplayName', '$F_{1z}$'); hold on;
plot(time_in_seconds, grf_2_z_interp, 'b', 'DisplayName', '$F_{2z}$'); hold on;
plot(time_in_seconds, grf_3_z_interp, 'k', 'DisplayName', '$F_{3z}$'); hold on;
xlabel('Time [s]');
ylabel('Ground Reaction Force [N]');
legend('Interpreter','latex','Location','eastoutside');  % 放在图右边
grid on;
fmtfig(20, 1, 'Times'); 


% 筛选时间区间内的数据
valid_indices = (time_in_seconds >= start_time_interval) & (time_in_seconds <= end_time_interval);
% 筛选出在指定时间区间内的所有数据
time_in_seconds_filtered = time_in_seconds(valid_indices);
position_x_filtered = position_x(valid_indices);
position_y_filtered = position_y(valid_indices);
position_z_filtered = position_z(valid_indices);

roll_filtered = roll(valid_indices);
pitch_filtered = pitch(valid_indices);
yaw_filtered = yaw(valid_indices);

velocity_x_filtered = velocity_x(valid_indices);
velocity_y_filtered = velocity_y(valid_indices);
velocity_z_filtered = velocity_z(valid_indices);
omega_x_filtered = omega_x(valid_indices);
omega_y_filtered = omega_y(valid_indices);
omega_z_filtered = omega_z(valid_indices);

% 使用线性插值筛选参考轨迹数据
traj_position_x_interp_filtered = traj_position_x_interp(valid_indices);
traj_position_y_interp_filtered = traj_position_y_interp(valid_indices);
traj_position_z_interp_filtered = traj_position_z_interp(valid_indices);

traj_roll_interp_filtered = traj_roll_interp(valid_indices);
traj_pitch_interp_filtered = traj_pitch_interp(valid_indices);
traj_yaw_interp_filtered = traj_yaw_interp(valid_indices);

traj_velocity_x_interp_filtered = traj_velocity_x_interp(valid_indices);
traj_velocity_y_interp_filtered = traj_velocity_y_interp(valid_indices);
traj_velocity_z_interp_filtered = traj_velocity_z_interp(valid_indices);

traj_omega_x_interp_filtered = traj_omega_x_interp(valid_indices);
traj_omega_y_interp_filtered = traj_omega_y_interp(valid_indices);
traj_omega_z_interp_filtered = traj_omega_z_interp(valid_indices);

grf_0_z_interp_filtered = grf_0_z_interp(valid_indices);
grf_1_z_interp_filtered = grf_1_z_interp(valid_indices);
grf_2_z_interp_filtered = grf_2_z_interp(valid_indices);
grf_3_z_interp_filtered = grf_3_z_interp(valid_indices);

% 绘图
figure;
subplot(3,1,1)
plot(time_in_seconds_filtered,velocity_x_filtered,'b-','DisplayName','$\dot{p}_x$'); hold on;
% plot(time_in_seconds_filtered,velocity_z_filtered,'b','DisplayName','$v_z$'); hold on;
plot(time_in_seconds_filtered, traj_velocity_x_interp_filtered, 'r--', 'DisplayName', '$\dot{p}_{x}^{d}$'); hold off;
% plot(time_in_seconds_filtered, traj_velocity_z_interp_filtered, 'b--', 'DisplayName', '$v_{z}^{d}$'); hold off;
% xlabel('Time [s]');
ylabel('$\dot{x}$ [m/s]', 'Interpreter', 'latex');
legend('Interpreter','latex');  % 放在图右边
% xlim([3 23]);
grid on;  % 例如：字体大小14，线宽2，字体为Times New Roman 

subplot(3,1,2)
plot(time_in_seconds_filtered,velocity_y_filtered,'b-','DisplayName','$\dot{p}_y$'); hold on;
plot(time_in_seconds_filtered, traj_velocity_y_interp_filtered, 'r--', 'DisplayName', '$\dot{p}_{y}^{d}$'); hold off;
% xlabel('Time [s]');
ylabel('$\dot{y}$ [m/s]', 'Interpreter', 'latex');
legend('Interpreter','latex');  % 放在图右边
% xlim([3 23]);
grid on;  % 例如：字体大小14，线宽2，字体为Times New Roman 

subplot(3,1,3)
plot(time_in_seconds_filtered,omega_x_filtered,'b-','DisplayName','$\omega_x$'); hold on;
plot(time_in_seconds_filtered,omega_y_filtered,'r-','DisplayName','$\omega_y$'); hold on;
plot(time_in_seconds_filtered,omega_z_filtered,'m-','DisplayName','$\omega_z$'); hold on;
plot(time_in_seconds_filtered, traj_omega_z_interp_filtered, 'k--', 'DisplayName', 'Ref'); hold off;
xlabel('Time [s]');
ylabel('$\omega$ [rad/s]', 'Interpreter', 'latex');
% ylabel('Angular Velocity [rad/s]');
legend('Interpreter','latex');  % 放在图右边
grid on;  % 例如：字体大小14，线宽2，字体为Times

% subplot(3,1,3)
% plot(time_in_seconds_filtered,velocity_z_filtered,'b','DisplayName','$v_z$'); hold on;
% plot(time_in_seconds_filtered, traj_velocity_y_interp_filtered, 'b--', 'DisplayName', '$v_{z}^{d}$'); hold off;
% xlabel('Time [s]');
% ylabel('$\dot{z}$ [m/s]', 'Interpreter', 'latex');
% legend('Interpreter','latex');  % 放在图右边
% grid on;  % 例如：字体大小14，线宽2，字体为Times New Roman 

% xlim([3 23]);
fmtfig(27, 3, 'Times');


figure;
subplot(4,1,1);
plot(time_in_seconds_filtered, position_z_filtered, 'b-', 'DisplayName', '$p_z$'); hold on;
plot(time_in_seconds_filtered, traj_position_z_interp_filtered-0.01, 'r--', 'DisplayName', '$p_{z}^{d}$'); hold off;
% xlabel('Time [s]');
ylabel('Height [m]');
% legend('Interpreter','latex','Location','eastoutside');  % 放在图右边
legend('Interpreter','latex');
grid on;

subplot(4,1,2);
plot(time_in_seconds_filtered, roll_filtered, 'b-', 'DisplayName', '$\phi$'); hold on;
plot(time_in_seconds_filtered, pitch_filtered, 'r-', 'DisplayName', '$\theta$'); hold on;
% plot(time_in_seconds_filtered, traj_roll_interp_filtered, 'b--', 'DisplayName', '$\phi^{d}$'); hold on;
plot(time_in_seconds_filtered, traj_pitch_interp_filtered, 'k--', 'DisplayName', 'Ref'); hold off;
hold off;
% xlabel('Time [s]');
ylabel('Orientation [rad]');
legend('Interpreter','latex');  % 放在图右边
grid on;

subplot(4,1,3);
plot(time_in_seconds_filtered, grf_0_z_interp_filtered, 'b', 'DisplayName', 'FL'); hold on;
plot(time_in_seconds_filtered, grf_1_z_interp_filtered, 'r', 'DisplayName', 'FR'); hold off;
% xlabel('Time [s]');
% ylabel('$u_z$ [N]', 'Interpreter', 'latex');
ylabel('Front [N]');
legend('Interpreter','latex');  % 放在图右边

subplot(4,1,4);


plot(time_in_seconds_filtered, grf_2_z_interp_filtered, 'm-', 'DisplayName', 'RL'); hold on;
plot(time_in_seconds_filtered, grf_3_z_interp_filtered, 'k-', 'DisplayName', 'RR'); hold off; 
xlabel('Time [s]');
ylabel('Rear [N]');
legend('Interpreter','latex');  % 放在图右边
grid on;
fmtfig(36, 4, 'Times');  % 例如：字体大小14，线宽2，字体为Times New Roman

% 
% figure;
% subplot(2,1,1)
% plot(time_in_seconds_filtered, grf_0_z_interp_filtered, 'b', 'DisplayName', 'FL'); hold on;
% plot(time_in_seconds_filtered, grf_1_z_interp_filtered, 'r', 'DisplayName', 'FR'); hold off;
% % xlabel('Time [s]');
% % ylabel('$u_z$ [N]', 'Interpreter', 'latex');
% ylabel('Front [N]');
% legend('Interpreter','latex');  % 放在图右边
% grid on;
% 
% subplot(2,1,2)
% plot(time_in_seconds_filtered, grf_2_z_interp_filtered, 'm-', 'DisplayName', 'RL'); hold on;
% plot(time_in_seconds_filtered, grf_3_z_interp_filtered, 'k-', 'DisplayName', 'RR'); hold off; 
% xlabel('Time [s]');
% ylabel('Rear [N]');
% legend('Interpreter','latex');  % 放在图右边
% grid on;
% 
% fmtfig(27, 3, 'Times');