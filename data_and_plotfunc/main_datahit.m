clear; clc;

PlotCfg.fs = 40;
PlotCfg.fn = 'Times New Roman';

% ---------------- Config ----------------
% folder = './experiment_data/9kg_417_0';  % 8-14s and 53s-57s
% folder = './experiment_data/12kg_417_0'; % 53-58s and 93-97s and 126s-131s
% folder = './experiment_data/15kg_417_0'; % fail: 7-11s&131-136s, success:60-65s & 94-98s
% folder = './experiment_data/rfmpc_9kg_418_0'; % 8-13s and 60-64s
folder = './experiment_data/rfmpc_12kg_418_0'; % 39-45s
name   = 'Ours';

PlotCfg.c_ref  = [0.4 0.4 0.4];              
PlotCfg.c_main = [0.850, 0.325, 0.098, 1.0]; 

PlotCfg.lw_ref  = 5;
PlotCfg.lw_main = 3.0;

dt_grid = 0.002;
t_max_cap = inf;

% ---------------- GRF-based alignment ----------------
dF_th = 80;        % 突变量阈值，单位 N，可自行调
K     = 1;         % 连续满足阈值的点数
pre_shift = 10.00;  % 若想让触发点前保留一点时间，可设为 0.05 之类

% ---------------- Load data ----------------
state_table = readtable(fullfile(folder, 'leg_controller_robot_state_topic.csv'));
t0_base = state_table.timestamp(1);

S = load_method_state_grf_raw(folder, t0_base);

% ---------------- Align start time using GRF jump ----------------
idx0 = find_grf_start_index(S, dF_th, K);

t0_align = S.grf_t(idx0) - pre_shift;
t0_align = max(t0_align, 0);

S = shift_method_time(S, t0_align);

% 只保留对齐后时间 >= 0 的部分
valid_state = S.t >= 0;
S.t     = S.t(valid_state);
S.px    = S.px(valid_state);
S.py    = S.py(valid_state);
S.pz    = S.pz(valid_state);
S.vx    = S.vx(valid_state);
S.vy    = S.vy(valid_state);
S.vz    = S.vz(valid_state);
S.wx    = S.wx(valid_state);
S.wy    = S.wy(valid_state);
S.wz    = S.wz(valid_state);
S.roll  = S.roll(valid_state);
S.pitch = S.pitch(valid_state);
S.yaw   = S.yaw(valid_state);

valid_grf = S.grf_t >= 0;
S.grf_t  = S.grf_t(valid_grf);
S.grf0z  = S.grf0z(valid_grf);
S.grf1z  = S.grf1z(valid_grf);
S.grf2z  = S.grf2z(valid_grf);
S.grf3z  = S.grf3z(valid_grf);

% 只基于实测数据时间生成绘图时间轴
t_end = min(max(S.t, [], 'omitnan'), max(S.grf_t, [], 'omitnan'));
t_end = min(t_end, t_max_cap);
t_grid = (0:dt_grid:t_end)';

% state_table = readtable(fullfile(folder, 'leg_controller_robot_state_topic.csv'));
% t0_base = state_table.timestamp(1);
% 
% S = load_method_state_grf_raw(folder, t0_base);
% 
% % 只基于实测数据时间生成绘图时间轴
% t_end = min(max(S.t, [], 'omitnan'), t_max_cap);
% t_grid = (0:dt_grid:t_end)';

% ---------------- Interpolate to common grid ----------------
M.name  = name;
M.color = PlotCfg.c_main;
M.lw    = PlotCfg.lw_main;

% measured
M.px    = interp1(S.t, S.px,    t_grid, 'linear', NaN);
M.py    = interp1(S.t, S.py,    t_grid, 'linear', NaN);
M.pz    = interp1(S.t, S.pz,    t_grid, 'linear', NaN);
M.roll  = interp1(S.t, S.roll,  t_grid, 'linear', NaN);
M.pitch = interp1(S.t, S.pitch, t_grid, 'linear', NaN);
M.yaw   = interp1(S.t, S.yaw,   t_grid, 'linear', NaN);

M.vx    = interp1(S.t, S.vx,    t_grid, 'linear', NaN);
M.vy    = interp1(S.t, S.vy,    t_grid, 'linear', NaN);
M.vz    = interp1(S.t, S.vz,    t_grid, 'linear', NaN);

M.wx    = interp1(S.t, S.wx,    t_grid, 'linear', NaN);
M.wy    = interp1(S.t, S.wy,    t_grid, 'linear', NaN);
M.wz    = interp1(S.t, S.wz,    t_grid, 'linear', NaN);

% GRF
M.grf0z = interp1(S.grf_t, S.grf0z, t_grid, 'linear', NaN);
M.grf1z = interp1(S.grf_t, S.grf1z, t_grid, 'linear', NaN);
M.grf2z = interp1(S.grf_t, S.grf2z, t_grid, 'linear', NaN);
M.grf3z = interp1(S.grf_t, S.grf3z, t_grid, 'linear', NaN);

% ---------------- Manually define reference ----------------
RefPlot.px    = zeros(size(t_grid));
RefPlot.py    = zeros(size(t_grid));
RefPlot.pz    = 0.27 * ones(size(t_grid));

RefPlot.roll  = zeros(size(t_grid));
RefPlot.pitch = zeros(size(t_grid));
RefPlot.yaw   = zeros(size(t_grid));

RefPlot.vx    = zeros(size(t_grid));
RefPlot.vy    = zeros(size(t_grid));
RefPlot.vz    = zeros(size(t_grid));

RefPlot.wx    = zeros(size(t_grid));
RefPlot.wy    = zeros(size(t_grid));
RefPlot.wz    = zeros(size(t_grid));

t_plot = t_grid;

% ---------------- Plots ----------------
% % plot_single_pose(t_plot, RefPlot, M, PlotCfg);
% plot_single_xy_pitch_dot(t_plot, RefPlot, M, PlotCfg);
% plot_single_height_roll_pitch(t_plot, RefPlot, M, PlotCfg);
% plot_single_grf(t_plot, M, PlotCfg);
% % plot_single_xy_path(RefPlot, M, PlotCfg);
% ---------------- Plots ----------------
plot_single_velocity(t_plot, RefPlot, M, PlotCfg);
plot_single_attitude(t_plot, RefPlot, M, PlotCfg);
plot_single_position(t_plot, RefPlot, M, PlotCfg);
plot_single_grf(t_plot, M, PlotCfg);

function idx0 = find_grf_start_index(S, dF_th, K)
    % 四足竖直GRF
    F = [S.grf0z(:), S.grf1z(:), S.grf2z(:), S.grf3z(:)];

    % 相邻时刻差分
    dF = diff(F, 1, 1);   % size = (N-1) x 4

    % 用四维变化向量的2范数作为"突变量合力"
    dF_norm = sqrt(sum(dF.^2, 2));

    flag = dF_norm > dF_th;

    idx0 = NaN;
    for i = 1:(numel(flag)-K+1)
        if all(flag(i:i+K-1))
            idx0 = i + 1;   % diff后的第i个对应原序列第i+1个采样点
            break;
        end
    end

    if isnan(idx0)
        idx0 = 1;
        warning('No GRF jump larger than threshold was found. Use first sample as alignment start.');
    end
end

function S2 = shift_method_time(S, t0_align)
    S2 = S;
    S2.t     = S.t     - t0_align;
    S2.grf_t = S.grf_t - t0_align;
end

%% ===================== Plot functions ====================
function plot_single_position(t, RefPlot, M, PlotCfg)
    figure;

    subplot(3,1,1); hold on; grid on;
    plot(t, RefPlot.px, '--', 'Color', PlotCfg.c_ref, ...
        'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$p_x^d$');
    plot(t, M.px, '-', 'Color', M.color, ...
        'LineWidth', M.lw, 'DisplayName', M.name);
    ylabel('$p_x$ [m]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    subplot(3,1,2); hold on; grid on;
    plot(t, RefPlot.py, '--', 'Color', PlotCfg.c_ref, ...
        'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$p_y^d$');
    plot(t, M.py, '-', 'Color', M.color, ...
        'LineWidth', M.lw, 'DisplayName', M.name);
    ylabel('$p_y$ [m]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    subplot(3,1,3); hold on; grid on;
    plot(t, RefPlot.pz, '--', 'Color', PlotCfg.c_ref, ...
        'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$p_z^d$');
    plot(t, M.pz, '-', 'Color', M.color, ...
        'LineWidth', M.lw, 'DisplayName', M.name);
    xlabel('Time [s]');
    ylabel('$p_z$ [m]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    apply_format(PlotCfg);
end

function plot_single_velocity(t, RefPlot, M, PlotCfg)
    figure;

    subplot(3,1,1); hold on; grid on;
    plot(t, RefPlot.vx, '--', 'Color', PlotCfg.c_ref, ...
        'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$v_x^d$');
    plot(t, M.vx, '-', 'Color', M.color, ...
        'LineWidth', M.lw, 'DisplayName', M.name);
    ylabel('$v_x$ [m/s]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    subplot(3,1,2); hold on; grid on;
    plot(t, RefPlot.vy, '--', 'Color', PlotCfg.c_ref, ...
        'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$v_y^d$');
    plot(t, M.vy, '-', 'Color', M.color, ...
        'LineWidth', M.lw, 'DisplayName', M.name);
    ylabel('$v_y$ [m/s]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    subplot(3,1,3); hold on; grid on;
    plot(t, RefPlot.vz, '--', 'Color', PlotCfg.c_ref, ...
        'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$v_z^d$');
    plot(t, M.vz, '-', 'Color', M.color, ...
        'LineWidth', M.lw, 'DisplayName', M.name);
    xlabel('Time [s]');
    ylabel('$v_z$ [m/s]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    apply_format(PlotCfg);
end

function plot_single_attitude(t, RefPlot, M, PlotCfg)
    figure;

    subplot(3,1,1); hold on; grid on;
    plot(t, RefPlot.roll, '--', 'Color', PlotCfg.c_ref, ...
        'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\phi^d$');
    plot(t, M.roll, '-', 'Color', M.color, ...
        'LineWidth', M.lw, 'DisplayName', M.name);
    ylabel('Roll $\phi$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    subplot(3,1,2); hold on; grid on;
    plot(t, RefPlot.pitch, '--', 'Color', PlotCfg.c_ref, ...
        'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\theta^d$');
    plot(t, M.pitch, '-', 'Color', M.color, ...
        'LineWidth', M.lw, 'DisplayName', M.name);
    ylabel('Pitch $\theta$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    subplot(3,1,3); hold on; grid on;
    plot(t, RefPlot.yaw, '--', 'Color', PlotCfg.c_ref, ...
        'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\psi^d$');
    plot(t, M.yaw, '-', 'Color', M.color, ...
        'LineWidth', M.lw, 'DisplayName', M.name);
    xlabel('Time [s]');
    ylabel('Yaw $\psi$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    apply_format(PlotCfg);
end

function plot_single_grf(t, M, PlotCfg)
    figure;

    subplot(2,1,1); hold on; grid on;
    plot(t, M.grf0z, '-',  'Color', M.color, 'LineWidth', 3, 'DisplayName', ['FL ' M.name]);
    plot(t, M.grf1z, '-.', 'Color', M.color, 'LineWidth', 3, 'DisplayName', ['FR ' M.name]);
    ylabel('Front GRF [N]');
    legend('Location','eastoutside');

    subplot(2,1,2); hold on; grid on;
    plot(t, M.grf2z, '-',  'Color', M.color, 'LineWidth', 3, 'DisplayName', ['RL ' M.name]);
    plot(t, M.grf3z, '-.', 'Color', M.color, 'LineWidth', 3, 'DisplayName', ['RR ' M.name]);
    xlabel('Time [s]');
    ylabel('Rear GRF [N]');
    legend('Location','eastoutside');

    apply_format(PlotCfg);
end

%% ===================== Utility functions =====================

function apply_format(PlotCfg)
    ax_list = findobj(gcf, 'Type', 'axes');
    for i = 1:length(ax_list)
        set(ax_list(i), ...
            'FontSize', PlotCfg.fs, ...
            'FontName', PlotCfg.fn, ...
            'Box', 'on', ...
            'LineWidth', 1.0, ...
            'XColor', 'k', ...
            'YColor', 'k');
        leg = findobj(ax_list(i), 'Type', 'legend');
        if ~isempty(leg)
            set(leg, 'FontSize', PlotCfg.fs * 0.85, 'Box', 'off');
        end
    end
    set(gcf, 'Color', 'w');
end

function S = load_method_state_grf_raw(folder, t0)
    state = readtable(fullfile(folder,'leg_controller_robot_state_topic.csv'));
    grf   = readtable(fullfile(folder,'leg_controller_grf_array.csv'));

    S.t = (state.timestamp - t0)/1e9;

    S.px = state.position_x;
    S.py = state.position_y;
    S.pz = state.position_z;

    S.vx = state.velocity_x;
    S.vy = state.velocity_y;
    S.vz = state.velocity_z;

    S.wx = state.omega_x;
    S.wy = state.omega_y;
    S.wz = state.omega_z;

    q = [state.orientation_w, state.orientation_x, state.orientation_y, state.orientation_z];
    eul = quat2eul(q);
    S.roll  = eul(:,3);
    S.pitch = eul(:,2);
    S.yaw   = eul(:,1);

    S.grf_t = (grf.timestamp - t0)/1e9;
    S.grf0z = grf.grf_0_z;
    S.grf1z = grf.grf_1_z;
    S.grf2z = grf.grf_2_z;
    S.grf3z = grf.grf_3_z;
end