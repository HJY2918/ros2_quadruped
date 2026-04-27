clear; clc;
PlotCfg.fs = 35;   % 字号 (稍微调小一点防止重叠)
PlotCfg.fn = 'Times New Roman';

% ---------------- Config (视觉配置) ----------------
% folders = { './manifoldmpc_sim1/', './rfmpc_sim1/'};
folders = { './experiment_data/oursMPC_line_0/', './experiment_data/RFMPC_line_0/'};
names   = { 'Ours', 'RF-MPC'};
t_search_starts = [0.0, 100.0]; % 为每个 folder 单独设置开始查找的起步时间 (单位: 秒)，例如 [2.5, 3.0]
Num = numel(folders);

% 黄金配色方案 (RGB + Alpha)
PlotCfg.c_ref  = [0.4 0.4 0.4];                % 参考轨迹: 深灰色
PlotCfg.c_base = [0.000, 0.447, 0.741, 0.65];  % RF-MPC: 科技蓝 (带 65% 透明度)
PlotCfg.c_ours = [0.850, 0.325, 0.098, 1.0];   % Ours: 砖红色 (完全不透明)

% 差异化线宽
PlotCfg.lw_ref  = 5; % 底层参考线最粗
PlotCfg.lw_base = 4.0; % 中间层略细
PlotCfg.lw_ours = 3.0; % 顶层最细，边缘能透出下面的蓝色

% xlim (时间窗口配置)
% 注：底层的 shift_time 逻辑已经把“找到的那个起始时间”统一平移对齐到了 t=0
% 因此这里的 0 就是你查找的起步点。只需要修改 plot_duration 即可控制往后画多少秒
PlotCfg.plot_duration = 9.8; % 想往后绘制的时间长度 (单位：秒，比如 20 秒)
PlotCfg.t_win = [1.0, PlotCfg.plot_duration];


v_th = 0.1;     
K    = 1;        
dt_grid = 0.002; 
t_max_cap = inf; 
use_window = true;

% ---------------- Load, find ref-start, shift time ----------------
S = cell(1,Num);      
Ref = cell(1,Num);    
t_end_each = nan(1,Num);

for i = 1:Num
    % 先单独读取 state 文件，获取全局基准时间 t0_base
    state_table = readtable(fullfile(folders{i}, 'leg_controller_robot_state_topic.csv'));
    t0_base = state_table.timestamp(1);
    
    Ref{i} = load_reference_raw(folders{i}, t0_base); 
    S{i}   = load_method_state_grf_raw(folders{i}, t0_base); 
    
    % 传入自定义查找起始时间，并防止 -500 后索引越界变成负数
    idx0 = max(1, find_ref_start_index(Ref{i}, v_th, K, t_search_starts(i)) - 500); 
    t0_ref = Ref{i}.t(idx0);
    
    Ref{i}.t0 = t0_ref;
    Ref{i} = shift_ref_time(Ref{i}, t0_ref); 
    S{i} = shift_method_time(S{i}, t0_ref);
    
    t_end_each(i) = min( max(Ref{i}.t,[],'omitnan'), max(S{i}.t,[],'omitnan') );
end

% ---------------- Common time grid ----------------
t_end = min(t_end_each);
t_end = min(t_end, t_max_cap);
t_grid = (0:dt_grid:t_end)';

% ---------------- Interpolate all to common grid ----------------
M = cell(1,Num);
for i = 1:Num
    M{i}.name  = names{i};
    % 分配各自的颜色和线宽
    if i == 1
        M{i}.color = PlotCfg.c_ours;
        M{i}.lw    = PlotCfg.lw_ours;
    else
        M{i}.color = PlotCfg.c_base;
        M{i}.lw    = PlotCfg.lw_base;
    end
    
    % measured
    M{i}.px    = interp1(S{i}.t, S{i}.px,    t_grid, 'linear', NaN);
    M{i}.py    = interp1(S{i}.t, S{i}.py,    t_grid, 'linear', NaN);
    M{i}.pz    = interp1(S{i}.t, S{i}.pz,    t_grid, 'linear', NaN);
    M{i}.roll = interp1(S{i}.t, S{i}.roll, t_grid, 'linear', NaN);
    M{i}.pitch = interp1(S{i}.t, S{i}.pitch, t_grid, 'linear', NaN);
    M{i}.yaw = interp1(S{i}.t, S{i}.yaw, t_grid, 'linear', NaN);
    M{i}.vx    = interp1(S{i}.t, S{i}.vx,    t_grid, 'linear', NaN);
    M{i}.vy    = interp1(S{i}.t, S{i}.vy,    t_grid, 'linear', NaN);
    M{i}.vz    = interp1(S{i}.t, S{i}.vz,    t_grid, 'linear', NaN);
    M{i}.wx    = interp1(S{i}.t, S{i}.wx,    t_grid, 'linear', NaN);
    M{i}.wy    = interp1(S{i}.t, S{i}.wy,    t_grid, 'linear', NaN);
    M{i}.wz    = interp1(S{i}.t, S{i}.wz,    t_grid, 'linear', NaN);
    % GRF
    M{i}.grf0z = interp1(S{i}.grf_t, S{i}.grf0z, t_grid, 'linear', NaN);
    M{i}.grf1z = interp1(S{i}.grf_t, S{i}.grf1z, t_grid, 'linear', NaN);
    M{i}.grf2z = interp1(S{i}.grf_t, S{i}.grf2z, t_grid, 'linear', NaN);
    M{i}.grf3z = interp1(S{i}.grf_t, S{i}.grf3z, t_grid, 'linear', NaN);
    
    M{i}.px_d    = interp1(Ref{i}.t, Ref{i}.px,    t_grid, 'linear', NaN);
    M{i}.py_d    = interp1(Ref{i}.t, Ref{i}.py,    t_grid, 'linear', NaN);
    M{i}.pz_d    = interp1(Ref{i}.t, Ref{i}.pz,    t_grid, 'linear', NaN);
    M{i}.roll_d = interp1(Ref{i}.t, Ref{i}.roll, t_grid, 'linear', NaN);
    M{i}.pitch_d = interp1(Ref{i}.t, Ref{i}.pitch, t_grid, 'linear', NaN);
    M{i}.yaw_d = interp1(Ref{i}.t, Ref{i}.yaw, t_grid, 'linear', NaN);
    M{i}.vx_d    = interp1(Ref{i}.t, Ref{i}.vx,    t_grid, 'linear', NaN);
    M{i}.vy_d    = interp1(Ref{i}.t, Ref{i}.vy,    t_grid, 'linear', NaN);
    M{i}.vz_d    = interp1(Ref{i}.t, Ref{i}.vz,    t_grid, 'linear', NaN);
    M{i}.wx_d    = interp1(Ref{i}.t, Ref{i}.wx,    t_grid, 'linear', NaN);
    M{i}.wy_d    = interp1(Ref{i}.t, Ref{i}.wy,    t_grid, 'linear', NaN);
    M{i}.wz_d    = interp1(Ref{i}.t, Ref{i}.wz,    t_grid, 'linear', NaN);
end

% Ref
RefPlot.px    = M{1}.px_d;
RefPlot.py    = M{1}.py_d;
RefPlot.pz    = M{1}.pz_d;
RefPlot.roll  = M{1}.roll_d;
RefPlot.pitch = M{1}.pitch_d;
RefPlot.yaw   = M{1}.yaw_d;
RefPlot.vx    = M{1}.vx_d;
RefPlot.vy    = M{1}.vy_d;
RefPlot.vz    = M{1}.vz_d;
RefPlot.wx    = M{1}.wx_d;
RefPlot.wy    = M{1}.wy_d;
RefPlot.wz    = M{1}.wz_d;

% ---------------- Window slice ----------------
if use_window
    idx = (t_grid >= PlotCfg.t_win(1)) & (t_grid <= PlotCfg.t_win(2));
    t_plot = t_grid(idx);
    RefPlot = slice_refplot(RefPlot, idx);
    for i=1:Num
        M{i} = slice_struct_by_index(M{i}, idx);
    end
else
    t_plot = t_grid;
end

% ---------------- Plots ----------------
% plot_compare_pose(t_plot, RefPlot, M, PlotCfg);
% plot_compare_twist(t_plot, RefPlot, M, PlotCfg);
plot_compare_xy_pitch_dot(t_plot, RefPlot, M, PlotCfg);  
% plot_compare_xy_pitch_dot2(t_plot, RefPlot, M, PlotCfg);                 
plot_compare_height_roll_pitch(t_plot, RefPlot, M, PlotCfg);      
plot_compare_grf(t_plot, M, PlotCfg);

% ---------------- RMSE statistics ----------------
RMSE = cell(1, Num);
for i = 1:Num
    RMSE{i} = compute_rmse_all(M{i}, RefPlot);
    fprintf('\n================ %s RMSE ================\n', M{i}.name);
    disp(struct2table(RMSE{i}, 'AsArray', true));
end

% 新增：X-Y 平面空间轨迹对比图
% plot_compare_xy_path(RefPlot, M, PlotCfg);
% plot_compare_normalized_error(t_plot, M, PlotCfg);

% ---------------- 重新设计的绘图辅助函数 ----------------

function plot_compare_xy_path(RefPlot, M, PlotCfg)
    figure;
    hold on; grid on;
    
    % 1. 底层参考轨迹 (最粗，灰色虚线)
    plot(RefPlot.px, RefPlot.py, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', 'Reference');
    
    % 2. 中层 RF-MPC (半透明蓝色)
    plot(M{2}.px, M{2}.py, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    
    % 3. 顶层 Ours (亮红色)
    plot(M{1}.px, M{1}.py, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    
    % 可选：标记起点，方便审稿人看出机器人的运动起点
    plot(RefPlot.px(1), RefPlot.py(1), 'ko', 'MarkerSize', 8, 'LineWidth', 2, 'DisplayName', 'Start Point');
    
    % 坐标轴与图例设置
    xlabel('$p_x$ [m]', 'Interpreter', 'latex');
    ylabel('$p_y$ [m]', 'Interpreter', 'latex');
    
    % 【极其关键】保证 X 轴和 Y 轴的数据比例是 1:1，否则你的菱形会被拉伸成长方形
    axis equal; 
    
    legend('Interpreter', 'latex', 'Location', 'best');
    
    apply_format(PlotCfg);
end

function plot_compare_pose(t, RefPlot, M, PlotCfg)
    figure;
    
    % Subplot 1: px 
    subplot(3,2,1); hold on; grid on;
    % 1. 底层参考轨迹
    % plot(t, M{1}.px_d, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', 'Ours $p_x^d$');
    % plot(t, M{2}.px_d, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', 'RF-MPC $p_x^d$');
    plot(t, M{1}.px_d, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$p_x^d$');
    % 2. 中层 RF-MPC
    plot(t, M{2}.px, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    % 3. 顶层 Ours
    plot(t, M{1}.px, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$p_x$ [m]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 3: py
    subplot(3,2,3); hold on; grid on;
    % 1. 底层参考轨迹
    % plot(t, M{1}.py_d, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', 'Ours $p_y^d$');
    % plot(t, M{2}.py_d, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', 'RF-MPC $p_y^d$');
    plot(t, M{1}.py_d, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$p_y^d$');
    % 2. 中层 RF-MPC
    plot(t, M{2}.py, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    % 3. 顶层 Ours
    plot(t, M{1}.py, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$p_y$ [m]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 5: pz
    subplot(3,2,5); hold on; grid on;
    % 1. 底层参考轨迹
    plot(t, RefPlot.pz, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$p_z^d$');
    % 2. 中层 RF-MPC
    plot(t, M{2}.pz, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    % 3. 顶层 Ours
    plot(t, M{1}.pz, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$p_z$ [m]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 2: roll
    subplot(3,2,2); hold on; grid on;
    plot(t, RefPlot.roll, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\phi^d$');
    plot(t, M{2}.roll, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.roll, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('Roll $\phi$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 4: pitch
    subplot(3,2,4); hold on; grid on;
    plot(t, RefPlot.pitch, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\theta^d$');
    plot(t, M{2}.pitch, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.pitch, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('Pitch $\theta$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 6: yaw
    subplot(3,2,6); hold on; grid on;
    % plot(t, M{1}.yaw_d, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', 'Ours $\psi^d$');
    % plot(t, M{2}.yaw_d, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', 'RF-MPC $\psi^d$');
    plot(t, M{1}.yaw_d, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\psi^d$');
    plot(t, M{2}.yaw, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.yaw, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    xlabel('Time [s]');
    ylabel('Yaw $\psi$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    apply_format(PlotCfg);
end

function plot_compare_twist(t, RefPlot, M, PlotCfg)
    figure;
    
    % Subplot 1: wx
    subplot(3,1,1); hold on; grid on;
    % 1. 底层参考轨迹
    plot(t, RefPlot.wx, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\omega_x^d$');
    % 2. 中层 RF-MPC
    plot(t, M{2}.wx, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    % 3. 顶层 Ours
    plot(t, M{1}.wx, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$\omega_x$ [rad/s]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 1: wy
    subplot(3,1,2); hold on; grid on;
    % 1. 底层参考轨迹
    plot(t, RefPlot.wy, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\omega_y^d$');
    % 2. 中层 RF-MPC
    plot(t, M{2}.wy, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    % 3. 顶层 Ours
    plot(t, M{1}.wy, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$\omega_y$ [rad/s]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 2: wz (Yaw rate)
    subplot(3,1,3); hold on; grid on;
    plot(t, RefPlot.wz, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\omega_z^d$');
    plot(t, M{2}.wz, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.wz, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    xlabel('Time [s]');
    ylabel('$\omega_z$ [rad/s]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    apply_format(PlotCfg);
end

function plot_compare_xy_pitch_dot(t, RefPlot, M, PlotCfg)
    figure;
    
    % Subplot 1: vx
    subplot(3,1,1); hold on; grid on;
    % 1. 先画底层的参考轨迹 (最粗，灰色虚线)
    plot(t, RefPlot.vx, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\dot{x}^d$');
    % 2. 再画 RF-MPC (中间层，半透明蓝)
    plot(t, M{2}.vx, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    % 3. 最后画 Ours (最顶层，亮红)
    plot(t, M{1}.vx, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$\dot{x}$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 2: vy
    subplot(3,1,2); hold on; grid on;
    plot(t, RefPlot.vy, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\dot{y}^d$');
    plot(t, M{2}.vy, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.vy, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$\dot{y}$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 2: wz (Yaw rate)
    subplot(3,1,3); hold on; grid on;
    plot(t, RefPlot.wz, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\omega_z^d$');
    plot(t, M{2}.wz, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.wz, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    xlabel('Time [s]');
    ylabel('$\omega_z$ [rad/s]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    apply_format(PlotCfg);
end

function plot_compare_xy_pitch_dot2(t, RefPlot, M, PlotCfg)
    figure;
    
    % Subplot 1: vx
    subplot(3,1,1); hold on; grid on;
    % 1. 先画底层的参考轨迹 (最粗，灰色虚线)
    plot(t, M{2}.vx_d, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\dot{x}^d$');
    plot(t, M{1}.vx_d, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', 'Ours $\dot{x}^d$');
    % 2. 再画 RF-MPC (中间层，半透明蓝)
    plot(t, M{2}.vx, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    % 3. 最后画 Ours (最顶层，亮红)
    plot(t, M{1}.vx, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$\dot{x}$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 2: vy
    subplot(3,1,2); hold on; grid on;
    plot(t, M{2}.vy_d, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\dot{y}^d$');
    plot(t, M{1}.vy_d, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', 'Ours $\dot{y}^d$');
    plot(t, M{2}.vy, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.vy, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$\dot{y}$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 2: wz (Yaw rate)
    subplot(3,1,3); hold on; grid on;
    plot(t, M{2}.wz_d, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\omega_z^d$');
    plot(t, M{1}.wz_d, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', 'Ours $\omega_z^d$');
    plot(t, M{2}.wz, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.wz, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    xlabel('Time [s]');
    ylabel('$\omega_z$ [rad/s]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    apply_format(PlotCfg);
end

function plot_compare_height_roll_pitch(t, RefPlot, M, PlotCfg)
    figure;
    
    % Subplot 1: pz (Height)
    subplot(3,1,1); hold on; grid on;
    plot(t, RefPlot.pz, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$p_z^d$');
    plot(t, M{2}.pz, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.pz, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylim([0.2 0.35]);
    ylabel('Height [m]');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 3: Roll
    subplot(3,1,2); hold on; grid on;
    plot(t, RefPlot.roll, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\phi^d$');
    plot(t, M{2}.roll, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.roll, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylim([-0.4 0.4]);
    ylabel('Roll $\phi$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 3: Pitch
    subplot(3,1,3); hold on; grid on;
    plot(t, RefPlot.pitch, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\theta^d$');
    plot(t, M{2}.pitch, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.pitch, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylim([-0.4 0.4]);
    xlabel('Time [s]');
    ylabel('Pitch [rad]');
    legend('Interpreter','latex','Location','eastoutside');

    
    
    apply_format(PlotCfg);
end

function plot_compare_grf(t, M, PlotCfg)
    % GRF的图例较多，为了防止杂乱，我们用实线表示前腿/左腿，点划线表示后腿/右腿
    figure;
    
    % Subplot 1: Front Legs
    subplot(2,1,1); hold on; grid on;
    plot(t, M{2}.grf0z, '-',  'Color', M{2}.color, 'LineWidth', 3, 'DisplayName', ['FL ' M{2}.name]);
    plot(t, M{2}.grf1z, '-.', 'Color', M{2}.color, 'LineWidth', 3, 'DisplayName', ['FR ' M{2}.name]);
    plot(t, M{1}.grf0z, '-',  'Color', M{1}.color, 'LineWidth', 3, 'DisplayName', ['FL ' M{1}.name]);
    plot(t, M{1}.grf1z, '-.', 'Color', M{1}.color, 'LineWidth', 3, 'DisplayName', ['FR ' M{1}.name]);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('Front GRF [N]');
    legend('Location','eastoutside');

    % Subplot 2: Rear Legs
    subplot(2,1,2); hold on; grid on;
    plot(t, M{2}.grf2z, '-',  'Color', M{2}.color, 'LineWidth', 3, 'DisplayName', ['RL ' M{2}.name]);
    plot(t, M{2}.grf3z, '-.', 'Color', M{2}.color, 'LineWidth', 3, 'DisplayName', ['RR ' M{2}.name]);
    plot(t, M{1}.grf2z, '-',  'Color', M{1}.color, 'LineWidth', 3, 'DisplayName', ['RL ' M{1}.name]);
    plot(t, M{1}.grf3z, '-.', 'Color', M{1}.color, 'LineWidth', 3, 'DisplayName', ['RR ' M{1}.name]);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    xlabel('Time [s]'); ylabel('Rear GRF [N]');
    legend('Location','eastoutside');
    
    apply_format(PlotCfg);
end

% ---------------- 自定义格式化函数 ----------------
% 为了防止你原有的 fmtfig 强制覆盖掉我们精心设置的差异化线宽，这里用一个安全的格式化函数替代。
function apply_format(PlotCfg)
    ax_list = findobj(gcf, 'Type', 'axes');
    for i = 1:length(ax_list)
        set(ax_list(i), 'FontSize', PlotCfg.fs, 'FontName', PlotCfg.fn, ...
            'Box', 'on', 'LineWidth', 1.0, 'XColor', 'k', 'YColor', 'k');
        % 优化图例
        leg = findobj(ax_list(i), 'Type', 'legend');
        if ~isempty(leg)
            set(leg, 'FontSize', PlotCfg.fs * 0.85, 'Box', 'off'); % 图例字号略小一点
        end
    end
    set(gcf, 'Color', 'w'); % 背景设为白色
end



% ===================== Functions =====================
function Ref = load_reference_raw(folder, t0)
    traj = readtable(fullfile(folder,'local_planner_reference_state.csv'));
    % 【修改】使用传入的全局 t0，而不是 traj.timestamp(1)
    Ref.t = (traj.timestamp - t0)/1e9;

    Ref.px = traj.position_d_x;
    Ref.py = traj.position_d_y;
    Ref.pz = traj.position_d_z;
    Ref.vx = traj.velocity_d_x; Ref.vy = traj.velocity_d_y; Ref.vz = traj.velocity_d_z;
    Ref.wx = traj.omega_d_x;
    Ref.wy = traj.omega_d_y;
    Ref.wz = traj.omega_d_z;
    q = [traj.orientation_d_w, traj.orientation_d_x, traj.orientation_d_y, traj.orientation_d_z];
    eul = quat2eul(q);
    Ref.roll = eul(:,3);
    Ref.pitch = eul(:,2);
    Ref.yaw = eul(:,1);
end

function S = load_method_state_grf_raw(folder, t0)
    state = readtable(fullfile(folder,'leg_controller_robot_state_topic.csv'));
    grf   = readtable(fullfile(folder,'leg_controller_grf_array.csv'));

    % 【修改】使用传入的全局 t0，而不是 state.timestamp(1)
    S.t = (state.timestamp - t0)/1e9;

    S.px = state.position_x;
    S.py = state.position_y;
    S.pz = state.position_z;
    S.vx = state.velocity_x; S.vy = state.velocity_y; S.vz = state.velocity_z;
    S.wx = state.omega_x;
    S.wy = state.omega_y;
    S.wz = state.omega_z;
    q = [state.orientation_w, state.orientation_x, state.orientation_y, state.orientation_z];
    eul = quat2eul(q);
    S.roll = eul(:,3);
    S.pitch = eul(:,2);
    S.yaw = eul(:,1);

    % grf 也使用同一个 t0
    S.grf_t = (grf.timestamp - t0)/1e9;
    S.grf0z = grf.grf_0_z; S.grf1z = grf.grf_1_z;
    S.grf2z = grf.grf_2_z; S.grf3z = grf.grf_3_z;
end


function idx0 = find_ref_start_index(Ref, v_th, K, t_search_start)
if nargin < 4
    t_search_start = 0;
end

% 找到满足 t >= t_search_start 的第一个索引作为查找起点
idx_start = find(Ref.t >= t_search_start, 1);
if isempty(idx_start)
    idx_start = 1;
end

vnorm = sqrt(Ref.vx.^2 + Ref.vy.^2 + Ref.vz.^2);

flag = vnorm > v_th;
% 从 idx_start 开始寻找第一个"连续K个为真"的位置
idx0 = NaN;
for i = idx_start:(numel(flag)-K+1)
    if all(flag(i:i+K-1))
        idx0 = i;
        break;
    end
end

if isnan(idx0)
    % 兜底：如果一直没超过阈值，就取查找的起始样本
    idx0 = idx_start;
end
end


function Ref2 = shift_ref_time(Ref, t0_ref)
Ref2 = Ref;
Ref2.t = Ref.t - t0_ref;
end


function S2 = shift_method_time(S, t0_ref)
S2 = S;
S2.t     = S.t     - t0_ref;
S2.grf_t = S.grf_t - t0_ref;
end


function R2 = slice_refplot(R, idx)
R2 = R;
f = fieldnames(R);
for k=1:numel(f)
    R2.(f{k}) = R.(f{k})(idx,:);
end
end


function S2 = slice_struct_by_index(S, idx)
S2 = S;
f = fieldnames(S);
for k = 1:numel(f)
    name = f{k};
    val = S.(name);
    if isnumeric(val) && size(val,1) == numel(idx)
        S2.(name) = val(idx,:);
    end
end
end

function RMSE = compute_rmse_all(Mi, RefPlot)
    RMSE = struct();

    RMSE.px = calc_rmse(Mi.px, RefPlot.px);
    RMSE.py = calc_rmse(Mi.py, RefPlot.py);
    RMSE.pz = calc_rmse(Mi.pz, RefPlot.pz);

    RMSE.roll  = calc_rmse_angle(Mi.roll,  RefPlot.roll);
    RMSE.pitch = calc_rmse_angle(Mi.pitch, RefPlot.pitch);
    RMSE.yaw   = calc_rmse_angle(Mi.yaw,   RefPlot.yaw);

    RMSE.vx = calc_rmse(Mi.vx, RefPlot.vx);
    RMSE.vy = calc_rmse(Mi.vy, RefPlot.vy);
    RMSE.vz = calc_rmse(Mi.vz, RefPlot.vz);

    RMSE.wx = calc_rmse(Mi.wx, RefPlot.wx);
    RMSE.wy = calc_rmse(Mi.wy, RefPlot.wy);
    RMSE.wz = calc_rmse(Mi.wz, RefPlot.wz);
end

function val = calc_rmse(x, xd)
    err = x - xd;
    valid = ~(isnan(err) | isinf(err));
    if any(valid)
        val = sqrt(mean(err(valid).^2));
    else
        val = NaN;
    end
end

function val = calc_rmse_angle(x, xd)
    err = wrapToPi(x - xd);
    valid = ~(isnan(err) | isinf(err));
    if any(valid)
        val = sqrt(mean(err(valid).^2));
    else
        val = NaN;
    end
end