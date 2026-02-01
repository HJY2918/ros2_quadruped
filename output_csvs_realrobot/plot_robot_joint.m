% 定义数据文件夹路径
data_folder = './go2_data2_sim/';
% 定义时间区间
start_time_interval = 8;  % 设置起始时间（单位：秒）
end_time_interval = 12;    % 设置结束时间（单位：秒）

% 加载数据
data = readtable(fullfile(data_folder, 'leg_controller_robot_state_topic.csv'));  % 加载 leg_controller_robot_state_topic.csv
traj_data = readtable(fullfile(data_folder, 'leg_controller_trajectry_robot_state.csv'));  % 加载参考轨迹数据
% ROS2 时间戳转换为相对时间（单位：秒）
timestamps = data.timestamp;
start_time = timestamps(1);  % 获取第一个时间戳
time_in_seconds = (timestamps - start_time) / 1e9;  % 转换为秒（ROS2 时间戳是纳秒）

FL_hip_joint_pos = data.FL_hip_joint;
FL_thigh_joint_pos = data.FL_thigh_joint;
FL_calf_joint_pos = data.FL_calf_joint;

FL_hip_joint_vel = data.FL_hip_jointv;
FL_thigh_joint_vel = data.FL_thigh_jointv;
FL_calf_joint_vel = data.FL_calf_jointv;


% 提取参考轨迹数据
traj_timestamps = traj_data.timestamp;  % 参考轨迹时间戳
traj_time_in_seconds = (traj_timestamps - start_time) / 1e9;  % 转换为秒

traj_FL_hip_joint_pos = traj_data.FL_hip_joint_d;
traj_FL_thigh_joint_pos = traj_data.FL_thigh_joint_d;
traj_FL_calf_joint_pos = traj_data.FL_calf_joint_d;

traj_FL_hip_joint_vel = traj_data.FL_hip_jointv_d;
traj_FL_thigh_joint_vel = traj_data.FL_thigh_jointv_d;
traj_FL_calf_joint_vel = traj_data.FL_calf_jointv_d;


% 使用线性插值对参考轨迹进行时间对齐
traj_FL_hip_joint_pos_interp = interp1(traj_time_in_seconds, traj_FL_hip_joint_pos, time_in_seconds, 'linear', 'extrap');
traj_FL_thigh_joint_pos_interp = interp1(traj_time_in_seconds, traj_FL_thigh_joint_pos, time_in_seconds, 'linear', 'extrap');
traj_FL_calf_joint_pos_interp = interp1(traj_time_in_seconds, traj_FL_calf_joint_pos, time_in_seconds, 'linear', 'extrap');

traj_FL_hip_joint_vel_interp = interp1(traj_time_in_seconds, traj_FL_hip_joint_vel, time_in_seconds, 'linear', 'extrap');
traj_FL_thigh_joint_vel_interp = interp1(traj_time_in_seconds, traj_FL_thigh_joint_vel, time_in_seconds, 'linear', 'extrap');
traj_FL_calf_joint_vel_interp = interp1(traj_time_in_seconds, traj_FL_calf_joint_vel, time_in_seconds, 'linear', 'extrap');

% 绘制关节位置和参考位置的图像
figure;
subplot(3,1,1)
plot(time_in_seconds, FL_hip_joint_pos, 'b-', 'DisplayName', '$q_1$'); hold on;
plot(time_in_seconds, traj_FL_hip_joint_pos_interp, 'r--', 'DisplayName', '$q_{1}^{d}$'); hold off;
xlabel('Time [s]');
ylabel('Hip Joint [rad]');
grid on;

subplot(3,1,2)
plot(time_in_seconds, FL_thigh_joint_pos, 'b-', 'DisplayName', '$q_2$'); hold on;
plot(time_in_seconds, traj_FL_thigh_joint_pos_interp, 'r--', 'DisplayName', '$q_{2}^{d}$'); hold off;
xlabel('Time [s]');
ylabel('Thigh Joint [rad]');
grid on;

subplot(3,1,3)
plot(time_in_seconds, FL_calf_joint_pos, 'b-', 'DisplayName', '$q_3$'); hold on;
plot(time_in_seconds, traj_FL_calf_joint_pos_interp, 'r--', 'DisplayName', '$q_{3}^{d}$'); hold off;
xlabel('Time [s]');
ylabel('Calf Joint [rad]');
grid on;
fmtfig(20, 1, 'Times');

% 绘制关节速度
figure;
subplot(3,1,1)
plot(time_in_seconds, FL_hip_joint_vel, 'b-', 'DisplayName', '$\dot{q}_1$'); hold on;
plot(time_in_seconds, traj_FL_hip_joint_vel_interp, 'r--', 'DisplayName', '$\dot{q}_{1}^{d}$'); hold off;
xlabel('Time [s]');
ylabel('Hip Joint Velocity [rad/s]');
grid on;

subplot(3,1,2)
plot(time_in_seconds, FL_thigh_joint_vel, 'b-', 'DisplayName', '$\dot{q}_2$'); hold on;
plot(time_in_seconds, traj_FL_thigh_joint_vel_interp, 'r--', 'DisplayName', '$\dot{q}_{2}^{d}$'); hold off;
xlabel('Time [s]');
ylabel('Thigh Joint Velocity [rad/s]');
grid on;

subplot(3,1,3)
plot(time_in_seconds, FL_calf_joint_vel, 'b-', 'DisplayName', '$\dot{q}_3$'); hold on;
plot(time_in_seconds, traj_FL_calf_joint_vel_interp, 'r--', 'DisplayName', '$\dot{q}_{3}^{d}$'); hold off;
xlabel('Time [s]');
ylabel('Calf Joint Velocity [rad/s]');
grid on;
fmtfig(20, 1, 'Times');


% 筛选时间区间内的数据
valid_indices = (time_in_seconds >= start_time_interval) & (time_in_seconds <= end_time_interval);
% 筛选出在指定时间区间内的所有数据
time_in_seconds_filtered = time_in_seconds(valid_indices);
FL_hip_joint_pos_filtered = FL_hip_joint_pos(valid_indices);
FL_thigh_joint_pos_filtered = FL_thigh_joint_pos(valid_indices);
FL_calf_joint_pos_filtered = FL_calf_joint_pos(valid_indices);

FL_hip_joint_vel_filtered = FL_hip_joint_vel(valid_indices);
FL_thigh_joint_vel_filtered = FL_thigh_joint_vel(valid_indices);
FL_calf_joint_vel_filtered = FL_calf_joint_vel(valid_indices);

traj_FL_hip_joint_pos_interp_filtered = traj_FL_hip_joint_pos_interp(valid_indices);
traj_FL_thigh_joint_pos_interp_filtered = traj_FL_thigh_joint_pos_interp(valid_indices);
traj_FL_calf_joint_pos_interp_filtered = traj_FL_calf_joint_pos_interp(valid_indices);

traj_FL_hip_joint_vel_interp_filtered = traj_FL_hip_joint_vel_interp(valid_indices);
traj_FL_thigh_joint_vel_interp_filtered = traj_FL_thigh_joint_vel_interp(valid_indices);
traj_FL_calf_joint_vel_interp_filtered = traj_FL_calf_joint_vel_interp(valid_indices);

figure;
subplot(3,1,1)
plot(time_in_seconds_filtered, FL_hip_joint_pos_filtered, 'b-', 'DisplayName', '$q_1$'); hold on;
plot(time_in_seconds_filtered, traj_FL_hip_joint_pos_interp_filtered, 'r--', 'DisplayName', '$q_{1}^{d}$'); hold off;
xlabel('Time [s]');
ylabel('Hip [rad]');
legend('Interpreter','latex'); 
grid on;

subplot(3,1,2)
plot(time_in_seconds_filtered, FL_thigh_joint_pos_filtered, 'b-', 'DisplayName', '$q_2$'); hold on;
plot(time_in_seconds_filtered, traj_FL_thigh_joint_pos_interp_filtered, 'r--', 'DisplayName', '$q_{2}^{d}$'); hold off;
xlabel('Time [s]');
ylabel('Thigh [rad]');
legend('Interpreter','latex'); 
grid on;

subplot(3,1,3)
plot(time_in_seconds_filtered, FL_calf_joint_pos_filtered, 'b-', 'DisplayName', '$q_3$'); hold on;
plot(time_in_seconds_filtered, traj_FL_calf_joint_pos_interp_filtered, 'r--', 'DisplayName', '$q_{3}^{d}$'); hold off;
xlabel('Time [s]');
ylabel('Calf [rad]');
legend('Interpreter','latex'); 
grid on;
fmtfig(36, 4, 'Times');

figure;
subplot(3,1,1)
plot(time_in_seconds_filtered, FL_hip_joint_vel_filtered, 'b-', 'DisplayName', '$\dot{q}_1$'); hold on;
plot(time_in_seconds_filtered, traj_FL_hip_joint_vel_interp_filtered, 'r--', 'DisplayName', '$\dot{q}_{1}^{d}$'); hold off;
xlabel('Time [s]');
ylabel('Hip [rad/s]');
legend('Interpreter','latex'); 
grid on;   
subplot(3,1,2)
plot(time_in_seconds_filtered, FL_thigh_joint_vel_filtered, 'b-', 'DisplayName', '$\dot{q}_2$'); hold on;
plot(time_in_seconds_filtered, traj_FL_thigh_joint_vel_interp_filtered, 'r--', 'DisplayName', '$\dot{q}_{2}^{d}$'); hold off;
xlabel('Time [s]');
ylabel('Thigh [rad/s]');
legend('Interpreter','latex'); 
grid on;

subplot(3,1,3)
plot(time_in_seconds_filtered, FL_calf_joint_vel_filtered, 'b-', 'DisplayName', '$\dot{q}_3$'); hold on;
plot(time_in_seconds_filtered, traj_FL_calf_joint_vel_interp_filtered, 'r--', 'DisplayName', '$\dot{q}_{3}^{d}$'); hold off;
xlabel('Time [s]');
ylabel('Calf [rad/s]');
legend('Interpreter','latex'); 
grid on;
fmtfig(36, 4, 'Times');
