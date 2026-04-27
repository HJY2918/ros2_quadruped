clear; clc;
PlotCfg.fs = 40;   % 字号 (稍微调小一点防止重叠)
PlotCfg.fn = 'Times New Roman';

% ---------------- Config (视觉配置) ----------------
folders = { './manifoldmpc_sim1/', './rfmpc_sim1/', './nmpc_sim1'};
names   = { 'Ours', 'RF-MPC', 'NMPC'};
Num = numel(folders);

% 黄金配色方案 (RGB + Alpha)
PlotCfg.c_ref  = [0.4 0.4 0.4];                % 参考轨迹: 深灰色
PlotCfg.c_base = [0.000, 0.447, 0.741, 0.65];  % RF-MPC: 科技蓝 (带 65% 透明度)
PlotCfg.c_nmpc = [0.466, 0.674, 0.188, 0.65];  % NMPC: 森林绿 (带 65% 透明度)
PlotCfg.c_ours = [0.850, 0.325, 0.098, 1.0];   % Ours: 砖红色 (完全不透明)

% 差异化线宽
PlotCfg.lw_ref  = 5.0; % 底层参考线最粗
PlotCfg.lw_nmpc = 3.0; % NMPC 线宽
PlotCfg.lw_base = 3.0; % 中间层略细
PlotCfg.lw_ours = 2.5; % 顶层最细，边缘能透出下面的颜色

% xlim
PlotCfg.t_win = [10, 25];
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
    
    idx0 = find_ref_start_index(Ref{i}, v_th, K)-500; 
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
    % 动态分配各自的颜色和线宽
    if i == 1
        M{i}.color = PlotCfg.c_ours;
        M{i}.lw    = PlotCfg.lw_ours;
    elseif i == 2
        M{i}.color = PlotCfg.c_base;
        M{i}.lw    = PlotCfg.lw_base;
    else
        M{i}.color = PlotCfg.c_nmpc;
        M{i}.lw    = PlotCfg.lw_nmpc;
    end
    
    % measured
    M{i}.px    = interp1(S{i}.t, S{i}.px,    t_grid, 'linear', NaN);
    M{i}.py    = interp1(S{i}.t, S{i}.py,    t_grid, 'linear', NaN);
    M{i}.pz    = interp1(S{i}.t, S{i}.pz,    t_grid, 'linear', NaN);
    M{i}.roll  = interp1(S{i}.t, S{i}.roll,  t_grid, 'linear', NaN);
    M{i}.pitch = interp1(S{i}.t, S{i}.pitch, t_grid, 'linear', NaN);
    M{i}.yaw   = interp1(S{i}.t, S{i}.yaw,   t_grid, 'linear', NaN);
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
    M{i}.roll_d  = interp1(Ref{i}.t, Ref{i}.roll,  t_grid, 'linear', NaN);
    M{i}.pitch_d = interp1(Ref{i}.t, Ref{i}.pitch, t_grid, 'linear', NaN);
    M{i}.yaw_d   = interp1(Ref{i}.t, Ref{i}.yaw,   t_grid, 'linear', NaN);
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
plot_compare_xy_pitch_dot(t_plot, RefPlot, M, PlotCfg);  
% plot_compare_xy_pitch_dot2(t_plot, RefPlot, M, PlotCfg);                 
plot_compare_height_roll_pitch(t_plot, RefPlot, M, PlotCfg);      
plot_compare_grf(t_plot, M, PlotCfg);
% plot_compare_xy_path(RefPlot, M, PlotCfg);
% plot_compare_normalized_error(t_plot, M, PlotCfg);

% ---------------- Plots ----------------
% ... (前面的画图函数)
% plot_compare_abs_errors(t_plot, RefPlot, M, PlotCfg);  % 新增：绝对误差对比图
% plot_compare_pose_errors(t_plot, RefPlot, M, PlotCfg); % 新增：高度与姿态误差对比图
% ---------------- Print Quantitative Metrics ----------------
print_rmse_table(RefPlot, M);

% ---------------- 重新设计的绘图辅助函数 ----------------
function print_rmse_table(RefPlot, M)
    fprintf('\n======================= RMSE Evaluation Table =======================\n');
    fprintf('%-10s | %-10s | %-10s | %-10s | %-10s | %-10s | %-10s\n', ...
        'Method', 'vx (m/s)', 'vy (m/s)', 'wz (rad/s)', 'pz (cm)', 'roll (rad)', 'pitch (rad)');
    fprintf(repmat('-', 1, 90)); fprintf('\n');

    Num = numel(M);
    % 正序遍历：1-Ours, 2-RF-MPC, 3-NMPC
    for i = 1:Num
        % 计算 RMSE: sqrt(mean((measured - reference)^2))
        % omitnan 用于忽略可能存在的 NaN 边界值，防止报错
        rmse_vx = sqrt(mean((M{i}.vx - RefPlot.vx).^2, 'omitnan'));
        rmse_vy = sqrt(mean((M{i}.vy - RefPlot.vy).^2, 'omitnan'));
        rmse_wz = sqrt(mean((M{i}.wz - RefPlot.wz).^2, 'omitnan'));
        
        % 高度误差通常很小，为了表格好看，放大 100 倍转为厘米 (cm)
        rmse_pz = sqrt(mean((M{i}.pz - RefPlot.pz).^2, 'omitnan')) * 100; 
        
        rmse_roll   = sqrt(mean((M{i}.roll - RefPlot.roll).^2, 'omitnan'));
        rmse_pitch  = sqrt(mean((M{i}.pitch - RefPlot.pitch).^2, 'omitnan'));
        
        % 格式化输出，保留 4 位小数
        fprintf('%-10s | %-10.4f | %-10.4f | %-10.4f | %-10.4f | %-10.4f | %-10.4f\n', ...
            M{i}.name, rmse_vx, rmse_vy, rmse_wz, rmse_pz, rmse_roll, rmse_pitch);
    end
    fprintf('=====================================================================\n\n');
end

function plot_compare_abs_errors(t, RefPlot, M, PlotCfg)
    figure;
    Num = numel(M);
    
    % Subplot 1: 前向速度误差 e_vx
    subplot(3,1,1); hold on; grid on;
    for i = Num:-1:1
        % 计算绝对误差
        e_vx = abs(M{i}.vx - RefPlot.vx);
        plot(t, e_vx, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    % 建议锁定下界为0，上界让MATLAB自动适应，或手动写死以对齐坐标轴
    % ylim([0, 0.3]); 
    ylabel('$|e_{vx}|$ [m/s]', 'Interpreter','latex');
    title('Absolute Tracking Errors', 'Interpreter','latex', 'FontSize', PlotCfg.fs);
    legend('Interpreter','latex','Location','eastoutside');
    
    % Subplot 2: 侧向漂移误差 e_vy (解耦能力的试金石)
    subplot(3,1,2); hold on; grid on;
    for i = Num:-1:1
        e_vy = abs(M{i}.vy - RefPlot.vy);
        plot(t, e_vy, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$|e_{vy}|$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    % Subplot 3: 转向角速度误差 e_wz
    subplot(3,1,3); hold on; grid on;
    for i = Num:-1:1
        e_wz = abs(M{i}.wz - RefPlot.wz);
        plot(t, e_wz, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    xlabel('Time [s]');
    ylabel('$|e_{\omega_z}|$ [rad/s]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    % 标出两个测试阶段的分界线 (11秒处)
    % 这样审稿人能清晰看到：在 11s 之后加入转向指令时，其他方法的误差突然激增
    for ax_idx = 1:3
        subplot(3,1,ax_idx);
        ylims = ylim;
        plot([11, 11], ylims, 'k--', 'LineWidth', 1.5, 'HandleVisibility', 'off');
    end
    
    apply_format(PlotCfg);
end

function plot_compare_pose_errors(t, RefPlot, M, PlotCfg)
    figure;
    Num = numel(M);
    
    % Subplot 1: 高度误差 e_pz
    subplot(3,1,1); hold on; grid on;
    for i = Num:-1:1
        e_pz = abs(M{i}.pz - RefPlot.pz);
        plot(t, e_pz, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$|e_{pz}|$ [m]', 'Interpreter','latex');
    title('Absolute Posture Errors', 'Interpreter','latex', 'FontSize', PlotCfg.fs);
    legend('Interpreter','latex','Location','eastoutside');
    
    % Subplot 2: Roll误差 e_roll
    subplot(3,1,2); hold on; grid on;
    for i = Num:-1:1
        e_roll = abs(M{i}.roll - RefPlot.roll);
        plot(t, e_roll, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$|e_{\phi}|$ [rad]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    % Subplot 3: Pitch误差 e_pitch
    subplot(3,1,3); hold on; grid on;
    for i = Num:-1:1
        e_pitch = abs(M{i}.pitch - RefPlot.pitch);
        plot(t, e_pitch, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    xlabel('Time [s]');
    ylabel('$|e_{\theta}|$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    % 标出两个测试阶段的分界线 (11秒处: 引入复合转向的时机)
    for ax_idx = 1:3
        subplot(3,1,ax_idx);
        ylims = ylim;
        plot([11, 11], ylims, 'k--', 'LineWidth', 1.5, 'HandleVisibility', 'off');
    end
    
    apply_format(PlotCfg);
end


function plot_compare_xy_path(RefPlot, M, PlotCfg)
    figure; hold on; grid on;
    Num = numel(M);
    % 1. 底层参考轨迹
    plot(RefPlot.px, RefPlot.py, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', 'Reference');
    
    % 2. 循环绘制各方法轨迹 (倒序绘制，确保 Ours 在顶层)
    for i = Num:-1:1
        plot(M{i}.px, M{i}.py, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
    end
    
    plot(RefPlot.px(1), RefPlot.py(1), 'ko', 'MarkerSize', 8, 'LineWidth', 2, 'DisplayName', 'Start Point');
    xlabel('$p_x$ [m]', 'Interpreter', 'latex');
    ylabel('$p_y$ [m]', 'Interpreter', 'latex');
    axis equal; 
    legend('Interpreter', 'latex', 'Location', 'best');
    apply_format(PlotCfg);
end

function plot_compare_xy_pitch_dot(t, RefPlot, M, PlotCfg)
    figure;
    Num = numel(M);
    
    % Subplot 1: vx
    subplot(3,1,1); hold on; grid on;
    plot(t, RefPlot.vx, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\dot{x}^d$');
    for i = Num:-1:1
        plot(t, M{i}.vx, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$\dot{x}$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    % Subplot 2: vy
    subplot(3,1,2); hold on; grid on;
    plot(t, RefPlot.vy, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\dot{y}^d$');
    for i = Num:-1:1
        plot(t, M{i}.vy, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$\dot{y}$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    % Subplot 3: wz (Yaw rate)
    subplot(3,1,3); hold on; grid on;
    plot(t, RefPlot.wz, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\omega_z^d$');
    for i = Num:-1:1
        plot(t, M{i}.wz, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    xlabel('Time [s]');
    ylabel('$\omega_z$ [rad/s]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    apply_format(PlotCfg);
end

function plot_compare_xy_pitch_dot2(t, RefPlot, M, PlotCfg)
    figure;
    Num = numel(M);
    
    % Subplot 1: vx
    subplot(3,1,1); hold on; grid on;
    for i = Num:-1:1
        plot(t, M{i}.vx_d, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', [M{i}.name ' $\dot{x}^d$']);
    end
    for i = Num:-1:1
        plot(t, M{i}.vx, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$\dot{x}$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    % Subplot 2: vy
    subplot(3,1,2); hold on; grid on;
    for i = Num:-1:1
        plot(t, M{i}.vy_d, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', [M{i}.name ' $\dot{y}^d$']);
    end
    for i = Num:-1:1
        plot(t, M{i}.vy, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$\dot{y}$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    % Subplot 3: wz
    subplot(3,1,3); hold on; grid on;
    for i = Num:-1:1
        plot(t, M{i}.wz_d, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', [M{i}.name ' $\omega_z^d$']);
    end
    for i = Num:-1:1
        plot(t, M{i}.wz, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    xlabel('Time [s]');
    ylabel('$\omega_z$ [rad/s]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    apply_format(PlotCfg);
end

function plot_compare_height_roll_pitch(t, RefPlot, M, PlotCfg)
    figure;
    Num = numel(M);
    
    % Subplot 1: pz (Height)
    subplot(3,1,1); hold on; grid on;
    plot(t, RefPlot.pz, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$p_z^d$');
    for i = Num:-1:1
        plot(t, M{i}.pz, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylim([0.2 0.35]);
    ylabel('Height [m]');
    legend('Interpreter','latex','Location','eastoutside');
    
    % Subplot 2: Roll
    subplot(3,1,2); hold on; grid on;
    plot(t, RefPlot.roll, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\phi^d$');
    for i = Num:-1:1
        plot(t, M{i}.roll, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylim([-0.4 0.4]);
    ylabel('Roll $\phi$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    % Subplot 3: Pitch
    subplot(3,1,3); hold on; grid on;
    plot(t, RefPlot.pitch, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\theta^d$');
    for i = Num:-1:1
        plot(t, M{i}.pitch, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylim([-0.4 0.4]);
    xlabel('Time [s]');
    ylabel('Pitch [rad]');
    legend('Interpreter','latex','Location','eastoutside');
    
    apply_format(PlotCfg);
end

function plot_compare_grf(t, M, PlotCfg)
    figure;
    Num = numel(M);
    
    % Subplot 1: Front Legs
    subplot(2,1,1); hold on; grid on;
    for i = Num:-1:1
        plot(t, M{i}.grf0z, '-',  'Color', M{i}.color, 'LineWidth', 1.5, 'DisplayName', [M{i}.name ' FL']);
        plot(t, M{i}.grf1z, '-.', 'Color', M{i}.color, 'LineWidth', 1.5, 'DisplayName', [M{i}.name ' FR']);
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('Front GRF [N]');
    legend('Location','eastoutside');
    
    % Subplot 2: Rear Legs
    subplot(2,1,2); hold on; grid on;
    for i = Num:-1:1
        plot(t, M{i}.grf2z, '-',  'Color', M{i}.color, 'LineWidth', 1.5, 'DisplayName', [M{i}.name ' RL']);
        plot(t, M{i}.grf3z, '-.', 'Color', M{i}.color, 'LineWidth', 1.5, 'DisplayName', [M{i}.name ' RR']);
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    xlabel('Time [s]'); ylabel('Rear GRF [N]');
    legend('Location','eastoutside');
    
    apply_format(PlotCfg);
end

% ---------------- 自定义格式化函数 ----------------
function apply_format(PlotCfg)
    ax_list = findobj(gcf, 'Type', 'axes');
    for i = 1:length(ax_list)
        set(ax_list(i), 'FontSize', PlotCfg.fs, 'FontName', PlotCfg.fn, ...
            'Box', 'on', 'LineWidth', 1.0, 'XColor', 'k', 'YColor', 'k');
        % 优化图例
        leg = findobj(ax_list(i), 'Type', 'legend');
        if ~isempty(leg)
            set(leg, 'FontSize', PlotCfg.fs * 0.85, 'Box', 'off'); 
        end
    end
    set(gcf, 'Color', 'w'); % 背景设为白色
end

% ===================== Functions =====================
function Ref = load_reference_raw(folder, t0)
    traj = readtable(fullfile(folder,'local_planner_reference_state.csv'));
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
    S.grf_t = (grf.timestamp - t0)/1e9;
    S.grf0z = grf.grf_0_z; S.grf1z = grf.grf_1_z;
    S.grf2z = grf.grf_2_z; S.grf3z = grf.grf_3_z;
end

function idx0 = find_ref_start_index(Ref, v_th, K)
    vnorm = sqrt(Ref.vx.^2 + Ref.vy.^2 + Ref.vz.^2);
    flag = vnorm > v_th;
    idx0 = NaN;
    for i = 1:(numel(flag)-K+1)
        if all(flag(i:i+K-1))
            idx0 = i;
            break;
        end
    end
    if isnan(idx0)
        idx0 = 1;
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