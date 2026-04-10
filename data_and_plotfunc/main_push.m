clear; clc;
PlotCfg.fs = 20;   % 字号 (稍微调小一点防止重叠)
PlotCfg.fn = 'Times New Roman';

% ---------------- Config (视觉配置) ----------------
% folders = { './manifoldmpc_sim_push/', './rfmpc_sim_push/'};
folders = {'./RFMPC_sin','./RFMPC_sin'};
names   = { 'Ours', 'RF-MPC'};
Num = numel(folders);

% 黄金配色方案 (RGB + Alpha)
PlotCfg.c_ref  = [0.4 0.4 0.4];                % 参考轨迹: 深灰色
PlotCfg.c_base = [0.000, 0.447, 0.741, 0.65];  % RF-MPC: 科技蓝 (带 65% 透明度)
PlotCfg.c_ours = [0.850, 0.325, 0.098, 1.0];   % Ours: 砖红色 (完全不透明)

% 差异化线宽
PlotCfg.lw_ref  = 5; % 底层参考线最粗
PlotCfg.lw_base = 3.0; % 中间层略细
PlotCfg.lw_ours = 2.5; % 顶层最细，边缘能透出下面的蓝色

% xlim
PlotCfg.t_win = [0, 3];


v_th = 0.02;     
K    = 1;        
dt_grid = 0.002; 
t_max_cap = inf; 
use_window = true;

% ---------------- Load, find ref-start, shift time ----------------
% ---------------- Load, find push-start, shift time ----------------
S = cell(1,Num);      
Ref = cell(1,Num);    
t_end_each = nan(1,Num);

% 【受击检测阈值】当机器人的实际合速度超过 0.05 m/s 时，判定为受击瞬间
% 如果你的推力比较小，可以把这个值改小(如 0.03)；如果推力很大，可以改大(如 0.1)
push_th = 0.05; 

for i = 1:Num
    % 1. 读取数据
    state_table = readtable(fullfile(folders{i}, 'leg_controller_robot_state_topic.csv'));
    t0_base = state_table.timestamp(1);
    
    Ref{i} = load_reference_raw(folders{i}, t0_base); 
    S{i}   = load_method_state_grf_raw(folders{i}, t0_base); 
    
    % 2. 【核心修改】在实际状态 S 中寻找受击瞬间的 index
    idx_push = find_push_start_index(S{i}, push_th)-500; 
    
    if isnan(idx_push)
        warning(['在 ', names{i}, ' 的数据中未检测到大于 ', num2str(push_th), ' m/s 的速度突变，请检查数据或调低 push_th！']);
        t0_align = S{i}.t(1); % 兜底：如果没找到，就用第一帧
    else
        t0_align = S{i}.t(idx_push);
    end
    
    % 3. 以"受击瞬间"作为相对时间 t=0，强制两组数据对齐
    Ref{i}.t0 = t0_align;
    Ref{i} = shift_ref_time(Ref{i}, t0_align); 
    S{i}   = shift_method_time(S{i}, t0_align);
    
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
RefPlot.zero  = M{1}.roll_d;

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
plot_compare_xyz_dot(t_plot, RefPlot, M, PlotCfg);                 
plot_compare_oritation(t_plot, RefPlot, M, PlotCfg);      
% plot_compare_grf(t_plot, M, PlotCfg);

% 新增：X-Y 平面空间轨迹对比图
% plot_compare_xy_path(RefPlot, M, PlotCfg);

% 新增：综合状态跟踪误差的正则化二范数 (针对抗冲击恢复)
plot_compare_normalized_error(t_plot, M, PlotCfg);

% ---------------- 重新设计的绘图辅助函数 ----------------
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
    xlabel('Time [s]');
    ylabel('Roll $\phi$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 4: pitch
    subplot(3,2,4); hold on; grid on;
    plot(t, RefPlot.pitch, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\theta^d$');
    plot(t, M{2}.pitch, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.pitch, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    xlabel('Time [s]');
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

function plot_compare_xyz_dot(t, RefPlot, M, PlotCfg)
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
    xlabel('Time [s]');
    ylabel('$\dot{y}$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 2: vz
    subplot(3,1,3); hold on; grid on;
    plot(t, RefPlot.vz, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\dot{z}^d$');
    plot(t, M{2}.vz, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.vz, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    xlabel('Time [s]');
    ylabel('$\dot{z}$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    apply_format(PlotCfg);
end

function plot_compare_oritation(t, RefPlot, M, PlotCfg)
    figure;
    % Subplot 3: Roll
    subplot(3,1,1); hold on; grid on;
    plot(t, RefPlot.roll, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\phi^d$');
    plot(t, M{2}.roll, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.roll, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylim([-0.4 0.4]);
    xlabel('Time [s]');
    ylabel('Roll $\phi$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 3: Pitch
    subplot(3,1,2); hold on; grid on;
    plot(t, RefPlot.pitch, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\theta^d$');
    plot(t, M{2}.pitch, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.pitch, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylim([-0.4 0.4]);
    % xlabel('Time [s]');
    ylabel('Pitch [rad]');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 3: Yaw
    subplot(3,1,3); hold on; grid on;
    plot(t, RefPlot.yaw, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\psi^d$');
    plot(t, M{2}.yaw, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.yaw, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylim([-0.4 0.4]);
    xlabel('Time [s]');
    ylabel('Yaw $\psi$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    apply_format(PlotCfg);
end

function plot_compare_normalized_error(t, M, PlotCfg)
    figure; hold on; grid on;
    
    % ==========================================================
    % 【正则化权重设置】
    % 因为速度(m/s)和角度(rad)量级不同，我们需要将其正则化。
    % 假设允许的最大速度偏差是 0.5 m/s，最大角度偏差是 0.2 rad
    % 那么我们通过除以最大偏差，将其转化为无量纲的百分比误差。
    % 你可以根据你受到冲击时的实际最大值来微调这两个因子。
    % ==========================================================
    max_v_dev = 1.0;  % 线速度的归一化基准 (m/s)
    max_a_dev = 0.5;  % 欧拉角的归一化基准 (rad)
    
    w_v = 1.0 / max_v_dev; 
    w_a = 1.0 / max_a_dev;
    
    % 权重向量: [vx, vy, vz, roll, pitch, yaw]
    weights = [w_v, w_v, w_v, w_a, w_a, w_a];
    % weights = [w_v, w_v, w_v, w_a, w_a];
    % 为了防止 Z-Order 遮挡，先画基线方法(C-MPC)，再画 Ours
    for i = 2:-1:1
        % 提取当前方法的 6 个状态 (参考轨迹默认为 0)
        % err_matrix = [M{i}.vx, M{i}.vy, M{i}.vz, M{i}.roll, M{i}.pitch,];
        err_matrix = [M{i}.vx, M{i}.vy, M{i}.vz, M{i}.roll, M{i}.pitch, M{i}.yaw];
        
        % 乘以正则化权重
        weighted_err = err_matrix .* weights;
        
        % 计算每一时刻的 2 范数: norm = sqrt(e1^2 + e2^2 + ... + e6^2)
        % 按照列维度求和 (参数 2 表示按行内求和)
        norm_error = sqrt(sum(weighted_err.^2, 2));
        
        % 画图
        plot(t, norm_error, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
    end
    
    % 坐标轴设置
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    % ylim([0, max_norm * 1.2]); % 视实际情况取消注释以锁定Y轴
    
    xlabel('Time [s]');
    ylabel('Normalized Error 2-Norm $||e||_W$', 'Interpreter', 'latex');
    
    legend('Interpreter', 'latex', 'Location', 'best'); % 自动寻找不遮挡的位置
    
    % 应用全局格式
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



function idx0 = find_push_start_index(S, push_th)
    % 计算机器人在每一个时刻的实际线速度模长
    vnorm = sqrt(S.vx.^2 + S.vy.^2 + S.vz.^2);
    
    % 找到第一个速度超过受击阈值的时刻
    idx0 = find(vnorm > push_th, 1);
    
    if isempty(idx0)
        idx0 = NaN;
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