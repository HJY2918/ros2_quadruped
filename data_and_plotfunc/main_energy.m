clear; clc;
PlotCfg.fs = 20;   % 字号 (稍微调小一点防止重叠)
PlotCfg.fn = 'Times New Roman';

% ---------------- Config (视觉配置) ----------------
% folders = { './manifoldmpc_sim2/'};
% folders = {'./experiment_data/RF_MPC_sim_2_0'};
folders = { './experiment_data/oursMPC_line_0/', './experiment_data/RFMPC_line_0/'};
names   = { 'Ours', 'RF-MPC'};
Num = numel(folders);

% 黄金配色方案 (RGB + Alpha)
PlotCfg.c_ref  = [0.4 0.4 0.4];                % 参考轨迹: 深灰色
PlotCfg.c_base = [0.000, 0.447, 0.741, 0.65];  % RF-MPC: 科技蓝 (带 65% 透明度)
PlotCfg.c_ours = [0.850, 0.325, 0.098, 1.0];   % Ours: 砖红色 (完全不透明)

% 定义关节的专属颜色 (Hip:蓝, Thigh:橙, Calf:黄)
PlotCfg.c_joints = { [0, 0.447, 0.741], [0.850, 0.325, 0.098], [0.929, 0.694, 0.125] };

% 差异化线宽
PlotCfg.lw_ref  = 4; % 底层参考线最粗
PlotCfg.lw_base = 2.0; % 中间层略细
PlotCfg.lw_ours = 1; % 顶层最细，边缘能透出下面的蓝色

% xlim
PlotCfg.t_win = [1.0, 9.8];
v_th = 0.02;     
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
    
    idx0 = find_ref_start_index(Ref{i}, v_th, K); 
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
    
    % measured states
    M{i}.px    = interp1(S{i}.t, S{i}.px,    t_grid, 'linear', NaN);
    M{i}.py    = interp1(S{i}.t, S{i}.py,    t_grid, 'linear', NaN);
    M{i}.pz    = interp1(S{i}.t, S{i}.pz,    t_grid, 'linear', NaN);
    M{i}.roll  = interp1(S{i}.t, S{i}.roll,  t_grid, 'linear', NaN);
    M{i}.pitch = interp1(S{i}.t, S{i}.pitch, t_grid, 'linear', NaN);
    M{i}.yaw   = interp1(S{i}.t, S{i}.yaw,   t_grid, 'linear', NaN);
    M{i}.vx    = interp1(S{i}.t, S{i}.vx,    t_grid, 'linear', NaN);
    M{i}.vy    = interp1(S{i}.t, S{i}.vy,    t_grid, 'linear', NaN);
    M{i}.wx    = interp1(S{i}.t, S{i}.wx,    t_grid, 'linear', NaN);
    M{i}.wy    = interp1(S{i}.t, S{i}.wy,    t_grid, 'linear', NaN);
    M{i}.wz    = interp1(S{i}.t, S{i}.wz,    t_grid, 'linear', NaN);
    
    % measured joints (FL leg)
    M{i}.q1  = interp1(S{i}.t, S{i}.q1,  t_grid, 'linear', NaN);
    M{i}.q2  = interp1(S{i}.t, S{i}.q2,  t_grid, 'linear', NaN);
    M{i}.q3  = interp1(S{i}.t, S{i}.q3,  t_grid, 'linear', NaN);
    M{i}.dq1 = interp1(S{i}.t, S{i}.dq1, t_grid, 'linear', NaN);
    M{i}.dq2 = interp1(S{i}.t, S{i}.dq2, t_grid, 'linear', NaN);
    M{i}.dq3 = interp1(S{i}.t, S{i}.dq3, t_grid, 'linear', NaN);
    
    % 对完整的 12 关节速度进行插值
    M{i}.dq_all = interp1(S{i}.t, S{i}.dq_all, t_grid, 'linear', NaN);
    
    % 对完整的 12 关节力矩进行插值
    [unique_t, ui] = unique(S{i}.cmd_t); 
    M{i}.tau_all = interp1(unique_t, S{i}.tau_all(ui, :), t_grid, 'linear', NaN);
    
    % GRF
    M{i}.grf0z = interp1(S{i}.grf_t, S{i}.grf0z, t_grid, 'linear', NaN);
    M{i}.grf1z = interp1(S{i}.grf_t, S{i}.grf1z, t_grid, 'linear', NaN);
    M{i}.grf2z = interp1(S{i}.grf_t, S{i}.grf2z, t_grid, 'linear', NaN);
    M{i}.grf3z = interp1(S{i}.grf_t, S{i}.grf3z, t_grid, 'linear', NaN);
    
    % reference states (已省略部分对齐代码以节省篇幅)
    M{i}.px_d    = interp1(Ref{i}.t, Ref{i}.px,    t_grid, 'linear', NaN);
    M{i}.q1_d  = interp1(Ref{i}.t, Ref{i}.q1,  t_grid, 'linear', NaN);
    % (此处保留了你原来的全部代码逻辑，由于字数限制在此简写，请完全保留你原来的 reference states 提取部分)
    M{i}.py_d    = interp1(Ref{i}.t, Ref{i}.py,    t_grid, 'linear', NaN);
    M{i}.pz_d    = interp1(Ref{i}.t, Ref{i}.pz,    t_grid, 'linear', NaN);
    M{i}.roll_d  = interp1(Ref{i}.t, Ref{i}.roll,  t_grid, 'linear', NaN);
    M{i}.pitch_d = interp1(Ref{i}.t, Ref{i}.pitch, t_grid, 'linear', NaN);
    M{i}.yaw_d   = interp1(Ref{i}.t, Ref{i}.yaw,   t_grid, 'linear', NaN);
    M{i}.vx_d    = interp1(Ref{i}.t, Ref{i}.vx,    t_grid, 'linear', NaN);
    M{i}.vy_d    = interp1(Ref{i}.t, Ref{i}.vy,    t_grid, 'linear', NaN);
    M{i}.wx_d    = interp1(Ref{i}.t, Ref{i}.wx,    t_grid, 'linear', NaN);
    M{i}.wy_d    = interp1(Ref{i}.t, Ref{i}.wy,    t_grid, 'linear', NaN);
    M{i}.wz_d    = interp1(Ref{i}.t, Ref{i}.wz,    t_grid, 'linear', NaN);
    M{i}.q2_d  = interp1(Ref{i}.t, Ref{i}.q2,  t_grid, 'linear', NaN);
    M{i}.q3_d  = interp1(Ref{i}.t, Ref{i}.q3,  t_grid, 'linear', NaN);
    M{i}.dq1_d = interp1(Ref{i}.t, Ref{i}.dq1, t_grid, 'linear', NaN);
    M{i}.dq2_d = interp1(Ref{i}.t, Ref{i}.dq2, t_grid, 'linear', NaN);
    M{i}.dq3_d = interp1(Ref{i}.t, Ref{i}.dq3, t_grid, 'linear', NaN);
end

% Extract Reference Plot structure
RefPlot.px    = M{1}.px_d;
RefPlot.py    = M{1}.py_d;
RefPlot.pz    = M{1}.pz_d;
RefPlot.roll  = M{1}.roll_d;
RefPlot.pitch = M{1}.pitch_d;
RefPlot.yaw   = M{1}.yaw_d;
RefPlot.vx    = M{1}.vx_d;
RefPlot.vy    = M{1}.vy_d;
RefPlot.wx    = M{1}.wx_d;
RefPlot.wy    = M{1}.wy_d;
RefPlot.wz    = M{1}.wz_d;
RefPlot.q1    = M{1}.q1_d;
RefPlot.q2    = M{1}.q2_d;
RefPlot.q3    = M{1}.q3_d;
RefPlot.dq1   = M{1}.dq1_d;
RefPlot.dq2   = M{1}.dq2_d;
RefPlot.dq3   = M{1}.dq3_d;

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

% ===================== 新增：功耗计算与输出 =====================
motor_efficiency = 0.75; % 假设电机和减速器综合效率为 75%

fprintf('\n==================== 功耗评估结果 ====================\n');
fprintf('评估时间窗口: [%.2f, %.2f] s\n', PlotCfg.t_win(1), PlotCfg.t_win(2));
for i = 1:Num
    % 瞬时机械功率 P = sum(abs(tau * dq)), 并在第二维度(列)上求和
    P_mech_instant = sum(abs(M{i}.tau_all .* M{i}.dq_all), 2);
    mean_P_mech = mean(P_mech_instant, 'omitnan');

    fprintf('--- [%s] ---\n', M{i}.name);
    fprintf('  平均电机机械功率 : %.2f W\n', mean_P_mech);
end
fprintf('======================================================\n\n');

% ---------------- Plots ----------------
% plot_compare_pose(t_plot, RefPlot, M, PlotCfg);
% plot_compare_twist(t_plot, RefPlot, M, PlotCfg);
% plot_compare_xy_dot(t_plot, RefPlot, M, PlotCfg);                 
% plot_compare_height_roll_pitch(t_plot, RefPlot, M, PlotCfg);      
% plot_compare_grf(t_plot, M, PlotCfg);
% plot_compare_xy_path(RefPlot, M, PlotCfg);
% plot_compare_joint_pos(t_plot, RefPlot, M, PlotCfg);
% plot_compare_joint_vel(t_plot, RefPlot, M, PlotCfg);

% 新增：绘制前腿(FL)的力矩对比图
% plot_compare_joint_effort(t_plot, M, PlotCfg);

% ---------------- Plots ----------------
% 只保留你要求的两幅四足全关节对比图
plot_all_legs_vel(t_plot, M, PlotCfg);
plot_all_legs_effort(t_plot, M, PlotCfg);


% ===================== Functions =====================
% ---------------- 1. 绘制4条腿的所有角速度 ----------------
function plot_all_legs_vel(t, M, PlotCfg)
    figure('Name', 'All Legs Joint Velocities', 'Position', [100, 100, 1600, 1000]);
    leg_names = {'FL Leg (Front Left)', 'FR Leg (Front Right)', 'RL Leg (Rear Left)', 'RR Leg (Rear Right)'};
    joint_labels = {'Hip', 'Thigh', 'Calf'};
    line_styles = {'-', '--'}; % 区分不同方法(如果引入了Baseline)
    
    for leg = 1:4
        subplot(2, 2, leg); hold on; grid on;
        for i = 1:length(M)
            for j = 1:3
                col_idx = (leg-1)*3 + j;
                plot(t, M{i}.dq_all(:, col_idx), line_styles{i}, ...
                    'Color', PlotCfg.c_joints{j}, 'LineWidth', M{i}.lw, ...
                    'DisplayName', [M{i}.name ' ' joint_labels{j}]);
            end
        end
        xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
        title(leg_names{leg}, 'Interpreter', 'latex', 'FontSize', PlotCfg.fs + 4);
        xlabel('Time [s]', 'Interpreter', 'latex');
        ylabel('$\dot{q}$ [rad/s]', 'Interpreter', 'latex');
        
        % 仅在第一个子图显示图例，避免遮挡数据
        if leg == 1
            legend('Interpreter','latex','Location','best', 'NumColumns', 1);
        end
    end
    apply_format(PlotCfg);
end

% ---------------- 2. 绘制4条腿的所有关节力矩 ----------------
function plot_all_legs_effort(t, M, PlotCfg)
    figure('Name', 'All Legs Joint Torques', 'Position', [150, 150, 1600, 1000]);
    leg_names = {'FL Leg (Front Left)', 'FR Leg (Front Right)', 'RL Leg (Rear Left)', 'RR Leg (Rear Right)'};
    joint_labels = {'Hip', 'Thigh', 'Calf'};
    line_styles = {'-', '--'}; 
    
    for leg = 1:4
        subplot(2, 2, leg); hold on; grid on;
        for i = 1:length(M)
            for j = 1:3
                col_idx = (leg-1)*3 + j;
                plot(t, M{i}.tau_all(:, col_idx), line_styles{i}, ...
                    'Color', PlotCfg.c_joints{j}, 'LineWidth', M{i}.lw, ...
                    'DisplayName', [M{i}.name ' ' joint_labels{j}]);
            end
        end
        xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
        title(leg_names{leg}, 'Interpreter', 'latex', 'FontSize', PlotCfg.fs + 4);
        xlabel('Time [s]', 'Interpreter', 'latex');
        ylabel('$\tau$ [Nm]', 'Interpreter', 'latex');
        
        if leg == 1
            legend('Interpreter','latex','Location','best', 'NumColumns', 1);
        end
    end
    apply_format(PlotCfg);
end
% ---------------- 新增：关节力矩跟踪对比图 ----------------
function plot_compare_joint_effort(t, M, PlotCfg)
    figure;
    
    % Subplot 1: tau1 (Hip)
    subplot(3,1,1); hold on; grid on;
    % plot(t, M{2}.tau_all(:,1), '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', [M{2}.name ' $\tau_{Hip}$']);
    plot(t, M{1}.tau_all(:,1), '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', [M{1}.name ' $\tau_{Hip}$']);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('Hip [Nm]');
    legend('Interpreter','latex','Location','eastoutside');
    
    % Subplot 2: tau2 (Thigh)
    subplot(3,1,2); hold on; grid on;
    % plot(t, M{2}.tau_all(:,2), '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', [M{2}.name ' $\tau_{Thigh}$']);
    plot(t, M{1}.tau_all(:,2), '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', [M{1}.name ' $\tau_{Thigh}$']);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('Thigh [Nm]');
    legend('Interpreter','latex','Location','eastoutside');
    
    % Subplot 3: tau3 (Calf)
    subplot(3,1,3); hold on; grid on;
    % plot(t, M{2}.tau_all(:,3), '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', [M{2}.name ' $\tau_{Calf}$']);
    plot(t, M{1}.tau_all(:,3), '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', [M{1}.name ' $\tau_{Calf}$']);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    xlabel('Time [s]');
    ylabel('Calf [Nm]');
    legend('Interpreter','latex','Location','eastoutside');
    
    apply_format(PlotCfg);
end

function plot_compare_joint_pos(t, RefPlot, M, PlotCfg)
    figure;
    
    % Subplot 1: q1 (Hip)
    subplot(3,1,1); hold on; grid on;
    plot(t, RefPlot.q1, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$q_{1}^{d}$');
    % plot(t, M{2}.q1, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', [M{2}.name ' $q_1$']);
    plot(t, M{1}.q1, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', [M{1}.name ' $q_1$']);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('Hip [rad]');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 2: q2 (Thigh)
    subplot(3,1,2); hold on; grid on;
    plot(t, RefPlot.q2, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$q_{2}^{d}$');
    % plot(t, M{2}.q2, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', [M{2}.name ' $q_2$']);
    plot(t, M{1}.q2, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', [M{1}.name ' $q_2$']);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('Thigh [rad]');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 3: q3 (Calf)
    subplot(3,1,3); hold on; grid on;
    plot(t, RefPlot.q3, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$q_{3}^{d}$');
    % plot(t, M{2}.q3, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', [M{2}.name ' $q_3$']);
    plot(t, M{1}.q3, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', [M{1}.name ' $q_3$']);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    xlabel('Time [s]');
    ylabel('Calf [rad]');
    legend('Interpreter','latex','Location','eastoutside');
    
    apply_format(PlotCfg);
end

function plot_compare_joint_vel(t, RefPlot, M, PlotCfg)
    figure;
    
    % Subplot 1: dq1 (Hip Vel)
    subplot(3,1,1); hold on; grid on;
    plot(t, RefPlot.dq1, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\dot{q}_{1}^{d}$');
    % plot(t, M{2}.dq1, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', [M{2}.name ' $\dot{q}_1$']);
    plot(t, M{1}.dq1, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', [M{1}.name ' $\dot{q}_1$']);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('Hip [rad/s]');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 2: dq2 (Thigh Vel)
    subplot(3,1,2); hold on; grid on;
    plot(t, RefPlot.dq2, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\dot{q}_{2}^{d}$');
    % plot(t, M{2}.dq2, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', [M{2}.name ' $\dot{q}_2$']);
    plot(t, M{1}.dq2, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', [M{1}.name ' $\dot{q}_2$']);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('Thigh [rad/s]');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 3: dq3 (Calf Vel)
    subplot(3,1,3); hold on; grid on;
    plot(t, RefPlot.dq3, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\dot{q}_{3}^{d}$');
    % plot(t, M{2}.dq3, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', [M{2}.name ' $\dot{q}_3$']);
    plot(t, M{1}.dq3, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', [M{1}.name ' $\dot{q}_3$']);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    xlabel('Time [s]');
    ylabel('Calf [rad/s]');
    legend('Interpreter','latex','Location','eastoutside');
    
    apply_format(PlotCfg);
end

% ---------------- 原有的绘图辅助函数 ----------------
function plot_compare_xy_path(RefPlot, M, PlotCfg)
    figure; hold on; grid on;
    plot(RefPlot.px, RefPlot.py, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', 'Reference');
    plot(M{2}.px, M{2}.py, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(M{1}.px, M{1}.py, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    plot(RefPlot.px(1), RefPlot.py(1), 'ko', 'MarkerSize', 8, 'LineWidth', 2, 'DisplayName', 'Start Point');
    xlabel('$p_x$ [m]', 'Interpreter', 'latex');
    ylabel('$p_y$ [m]', 'Interpreter', 'latex');
    axis equal; 
    legend('Interpreter', 'latex', 'Location', 'best');
    apply_format(PlotCfg);
end

function plot_compare_pose(t, RefPlot, M, PlotCfg)
    figure;
    subplot(3,2,1); hold on; grid on;
    plot(t, RefPlot.px, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$p_x^d$');
    plot(t, M{2}.px, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.px, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$p_x$ [m]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    subplot(3,2,3); hold on; grid on;
    plot(t, RefPlot.py, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$p_y^d$');
    plot(t, M{2}.py, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.py, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$p_y$ [m]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    subplot(3,2,5); hold on; grid on;
    plot(t, RefPlot.pz, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$p_z^d$');
    plot(t, M{2}.pz, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.pz, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$p_z$ [m]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    subplot(3,2,2); hold on; grid on;
    plot(t, RefPlot.roll, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\phi^d$');
    plot(t, M{2}.roll, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.roll, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    xlabel('Time [s]');
    ylabel('Roll $\phi$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    subplot(3,2,4); hold on; grid on;
    plot(t, RefPlot.pitch, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\theta^d$');
    plot(t, M{2}.pitch, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.pitch, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    xlabel('Time [s]');
    ylabel('Pitch $\theta$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    subplot(3,2,6); hold on; grid on;
    plot(t, RefPlot.yaw, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\psi^d$');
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
    subplot(3,1,1); hold on; grid on;
    plot(t, RefPlot.wx, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\omega_x^d$');
    plot(t, M{2}.wx, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.wx, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$\omega_x$ [rad/s]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    subplot(3,1,2); hold on; grid on;
    plot(t, RefPlot.wy, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\omega_y^d$');
    plot(t, M{2}.wy, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.wy, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$\omega_y$ [rad/s]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');
    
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

function plot_compare_xy_dot(t, RefPlot, M, PlotCfg)
    figure;
    subplot(2,1,1); hold on; grid on;
    plot(t, RefPlot.vx, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\dot{x}^d$');
    plot(t, M{2}.vx, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.vx, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$\dot{x}$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    subplot(2,1,2); hold on; grid on;
    plot(t, RefPlot.vy, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\dot{y}^d$');
    plot(t, M{2}.vy, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.vy, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    xlabel('Time [s]');
    ylabel('$\dot{y}$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    apply_format(PlotCfg);
end

function plot_compare_height_roll_pitch(t, RefPlot, M, PlotCfg)
    figure;
    subplot(3,1,1); hold on; grid on;
    plot(t, RefPlot.pz, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$p_z^d$');
    plot(t, M{2}.pz, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.pz, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylim([0.2 0.35]);
    ylabel('Height [m]');
    legend('Interpreter','latex','Location','eastoutside');
    
    subplot(3,1,2); hold on; grid on;
    plot(t, RefPlot.roll, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\phi^d$');
    plot(t, M{2}.roll, '-', 'Color', M{2}.color, 'LineWidth', M{2}.lw, 'DisplayName', M{2}.name);
    plot(t, M{1}.roll, '-', 'Color', M{1}.color, 'LineWidth', M{1}.lw, 'DisplayName', M{1}.name);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylim([-0.4 0.4]);
    ylabel('Roll [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');
    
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
    figure;
    subplot(2,1,1); hold on; grid on;
    plot(t, M{2}.grf0z, '-',  'Color', M{2}.color, 'LineWidth', 1.5, 'DisplayName', [M{2}.name ' FL']);
    plot(t, M{2}.grf1z, '-.', 'Color', M{2}.color, 'LineWidth', 1.5, 'DisplayName', [M{2}.name ' FR']);
    plot(t, M{1}.grf0z, '-',  'Color', M{1}.color, 'LineWidth', 1.5, 'DisplayName', [M{1}.name ' FL']);
    plot(t, M{1}.grf1z, '-.', 'Color', M{1}.color, 'LineWidth', 1.5, 'DisplayName', [M{1}.name ' FR']);
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('Front GRF [N]');
    legend('Location','eastoutside');
    
    subplot(2,1,2); hold on; grid on;
    plot(t, M{2}.grf2z, '-',  'Color', M{2}.color, 'LineWidth', 1.5, 'DisplayName', [M{2}.name ' RL']);
    plot(t, M{2}.grf3z, '-.', 'Color', M{2}.color, 'LineWidth', 1.5, 'DisplayName', [M{2}.name ' RR']);
    plot(t, M{1}.grf2z, '-',  'Color', M{1}.color, 'LineWidth', 1.5, 'DisplayName', [M{1}.name ' RL']);
    plot(t, M{1}.grf3z, '-.', 'Color', M{1}.color, 'LineWidth', 1.5, 'DisplayName', [M{1}.name ' RR']);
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

% ===================== Data Extraction Functions =====================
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
    
    % 新增：读取参考关节数据并对其进行插值对齐时间
    try
        joint_traj = readtable(fullfile(folder,'leg_controller_trajectry_robot_state.csv'));
        joint_t = (joint_traj.timestamp - t0)/1e9;
        
        Ref.q1  = interp1(joint_t, joint_traj.FL_hip_joint_d,    Ref.t, 'linear', 'extrap');
        Ref.q2  = interp1(joint_t, joint_traj.FL_thigh_joint_d,  Ref.t, 'linear', 'extrap');
        Ref.q3  = interp1(joint_t, joint_traj.FL_calf_joint_d,   Ref.t, 'linear', 'extrap');
        Ref.dq1 = interp1(joint_t, joint_traj.FL_hip_jointv_d,   Ref.t, 'linear', 'extrap');
        Ref.dq2 = interp1(joint_t, joint_traj.FL_thigh_jointv_d, Ref.t, 'linear', 'extrap');
        Ref.dq3 = interp1(joint_t, joint_traj.FL_calf_jointv_d,  Ref.t, 'linear', 'extrap');
    catch
        % 如果文件找不到，避免报错
        Ref.q1 = NaN(size(Ref.t)); Ref.q2 = NaN(size(Ref.t)); Ref.q3 = NaN(size(Ref.t));
        Ref.dq1 = NaN(size(Ref.t)); Ref.dq2 = NaN(size(Ref.t)); Ref.dq3 = NaN(size(Ref.t));
    end
end

function S = load_method_state_grf_raw(folder, t0)
    state = readtable(fullfile(folder,'leg_controller_robot_state_topic.csv'));
    grf   = readtable(fullfile(folder,'leg_controller_grf_array.csv'));
    
    S.t = (state.timestamp - t0)/1e9;
    S.px = state.position_x; S.py = state.position_y; S.pz = state.position_z;
    S.vx = state.velocity_x; S.vy = state.velocity_y; S.vz = state.velocity_z;
    S.wx = state.omega_x; S.wy = state.omega_y; S.wz = state.omega_z;
    q = [state.orientation_w, state.orientation_x, state.orientation_y, state.orientation_z];
    eul = quat2eul(q);
    S.roll = eul(:,3); S.pitch = eul(:,2); S.yaw = eul(:,1);
    
    S.q1  = state.FL_hip_joint; S.q2  = state.FL_thigh_joint; S.q3  = state.FL_calf_joint;
    S.dq1 = state.FL_hip_jointv; S.dq2 = state.FL_thigh_jointv; S.dq3 = state.FL_calf_jointv;
    
    % 新增：提取全部12个关节的角速度
    S.dq_all = [state.FL_hip_jointv, state.FL_thigh_jointv, state.FL_calf_jointv, ...
                state.FR_hip_jointv, state.FR_thigh_jointv, state.FR_calf_jointv, ...
                state.RL_hip_jointv, state.RL_thigh_jointv, state.RL_calf_jointv, ...
                state.RR_hip_jointv, state.RR_thigh_jointv, state.RR_calf_jointv];

    % 新增：极其鲁棒的力矩提取（优先读取指令力矩，若没有则退化读取传感器实际力矩）
    try
        cmd = readtable(fullfile(folder,'leg_controller_leg_command_array.csv'));
        S.cmd_t = (cmd.timestamp - t0)/1e9;
        S.tau_all = [cmd.FL_hip_effort, cmd.FL_thigh_effort, cmd.FL_calf_effort, ...
                     cmd.FR_hip_effort, cmd.FR_thigh_effort, cmd.FR_calf_effort, ...
                     cmd.RL_hip_effort, cmd.RL_thigh_effort, cmd.RL_calf_effort, ...
                     cmd.RR_hip_effort, cmd.RR_thigh_effort, cmd.RR_calf_effort];
    catch
        disp(['⚠️ 警告: ', folder, ' 目录下找不到 leg_command_array.csv，自动降级使用测量的实际力矩 (_jointe) 计算功耗']);
        S.cmd_t = S.t;
        S.tau_all = [state.FL_hip_jointe, state.FL_thigh_jointe, state.FL_calf_jointe, ...
                     state.FR_hip_jointe, state.FR_thigh_jointe, state.FR_calf_jointe, ...
                     state.RL_hip_jointe, state.RL_thigh_jointe, state.RL_calf_jointe, ...
                     state.RR_hip_jointe, state.RR_thigh_jointe, state.RR_calf_jointe];
    end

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