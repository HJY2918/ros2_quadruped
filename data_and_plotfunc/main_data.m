clear; clc;

PlotCfg.fs = 40;
PlotCfg.fn = 'Times New Roman';

% ---------------- Config ----------------
folder = './experiment_data/oursMPC_sin_2_0/';
% folder = './experiment_data/RFMPC_sin_0';
% folder = './experiment_data/ourmpcsin4_22_0';
% folder = './experiment_data/oursMPC_terrain_0'; % 148s and 185s
% folder = './experiment_data/RFMPC_terrain_0'; % 160s and 200s
name   = 'Ours';

PlotCfg.c_ref  = [0.4 0.4 0.4];              
PlotCfg.c_main = [0.850, 0.325, 0.098, 1.0]; 

PlotCfg.lw_ref  = 5;
PlotCfg.lw_main = 3.0;

v_th = 0.1;
K    = 1;
dt_grid = 0.002;
t_max_cap = inf;

% ---------------- Load data ----------------
state_table = readtable(fullfile(folder, 'leg_controller_robot_state_topic.csv'));
t0_base = state_table.timestamp(1);

Ref = load_reference_raw(folder, t0_base);
S   = load_method_state_grf_raw(folder, t0_base);

idx0 = find_ref_start_index(Ref, v_th, K) - 500;
idx0 = max(idx0, 1);   % 防止越界
t0_ref = Ref.t(idx0);

Ref.t0 = t0_ref;
Ref = shift_ref_time(Ref, t0_ref);
S   = shift_method_time(S, t0_ref);

t_end = min(max(Ref.t, [], 'omitnan'), max(S.t, [], 'omitnan'));
t_end = min(t_end, t_max_cap);
t_grid = (0:dt_grid:t_end)';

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

% reference
RefPlot.px    = interp1(Ref.t, Ref.px,    t_grid, 'linear', NaN);
RefPlot.py    = interp1(Ref.t, Ref.py,    t_grid, 'linear', NaN);
RefPlot.pz    = interp1(Ref.t, Ref.pz,    t_grid, 'linear', NaN);
RefPlot.roll  = interp1(Ref.t, Ref.roll,  t_grid, 'linear', NaN);
RefPlot.pitch = interp1(Ref.t, Ref.pitch, t_grid, 'linear', NaN);
RefPlot.yaw   = interp1(Ref.t, Ref.yaw,   t_grid, 'linear', NaN);

RefPlot.vx    = interp1(Ref.t, Ref.vx,    t_grid, 'linear', NaN);
RefPlot.vy    = interp1(Ref.t, Ref.vy,    t_grid, 'linear', NaN);
RefPlot.vz    = interp1(Ref.t, Ref.vz,    t_grid, 'linear', NaN);

RefPlot.wx    = interp1(Ref.t, Ref.wx,    t_grid, 'linear', NaN);
RefPlot.wy    = interp1(Ref.t, Ref.wy,    t_grid, 'linear', NaN);
RefPlot.wz    = interp1(Ref.t, Ref.wz,    t_grid, 'linear', NaN);

t_plot = t_grid;

% ---------------- Plots ----------------
% plot_single_pose(t_plot, RefPlot, M, PlotCfg);
plot_single_xy_pitch_dot(t_plot, RefPlot, M, PlotCfg);
plot_single_height_roll_pitch(t_plot, RefPlot, M, PlotCfg);
plot_single_grf(t_plot, M, PlotCfg);
% plot_single_xy_path(RefPlot, M, PlotCfg);

%% ===================== Plot functions =====================

function plot_single_xy_path(RefPlot, M, PlotCfg)
    figure;
    hold on; grid on;

    plot(RefPlot.px, RefPlot.py, '--', ...
        'Color', PlotCfg.c_ref, ...
        'LineWidth', PlotCfg.lw_ref, ...
        'DisplayName', 'Reference');

    plot(M.px, M.py, '-', ...
        'Color', M.color, ...
        'LineWidth', M.lw, ...
        'DisplayName', M.name);

    plot(RefPlot.px(1), RefPlot.py(1), 'ko', ...
        'MarkerSize', 8, ...
        'LineWidth', 2, ...
        'DisplayName', 'Start Point');

    xlabel('$p_x$ [m]', 'Interpreter', 'latex');
    ylabel('$p_y$ [m]', 'Interpreter', 'latex');
    axis equal;
    legend('Interpreter', 'latex', 'Location', 'best');

    apply_format(PlotCfg);
end

function plot_single_pose(t, RefPlot, M, PlotCfg)
    figure;

    subplot(3,2,1); hold on; grid on;
    plot(t, RefPlot.px, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$p_x^d$');
    plot(t, M.px, '-', 'Color', M.color, 'LineWidth', M.lw, 'DisplayName', M.name);
    ylabel('$p_x$ [m]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    subplot(3,2,3); hold on; grid on;
    plot(t, RefPlot.py, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$p_y^d$');
    plot(t, M.py, '-', 'Color', M.color, 'LineWidth', M.lw, 'DisplayName', M.name);
    ylabel('$p_y$ [m]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    subplot(3,2,5); hold on; grid on;
    plot(t, RefPlot.pz, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$p_z^d$');
    plot(t, M.pz, '-', 'Color', M.color, 'LineWidth', M.lw, 'DisplayName', M.name);
    ylabel('$p_z$ [m]', 'Interpreter', 'latex');
    xlabel('Time [s]');
    legend('Interpreter','latex','Location','eastoutside');

    subplot(3,2,2); hold on; grid on;
    plot(t, RefPlot.roll, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\phi^d$');
    plot(t, M.roll, '-', 'Color', M.color, 'LineWidth', M.lw, 'DisplayName', M.name);
    ylabel('Roll $\phi$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    subplot(3,2,4); hold on; grid on;
    plot(t, RefPlot.pitch, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\theta^d$');
    plot(t, M.pitch, '-', 'Color', M.color, 'LineWidth', M.lw, 'DisplayName', M.name);
    ylabel('Pitch $\theta$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    subplot(3,2,6); hold on; grid on;
    plot(t, RefPlot.yaw, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\psi^d$');
    plot(t, M.yaw, '-', 'Color', M.color, 'LineWidth', M.lw, 'DisplayName', M.name);
    ylabel('Yaw $\psi$ [rad]', 'Interpreter', 'latex');
    xlabel('Time [s]');
    legend('Interpreter','latex','Location','eastoutside');

    apply_format(PlotCfg);
end

function plot_single_xy_pitch_dot(t, RefPlot, M, PlotCfg)
    figure;

    subplot(3,1,1); hold on; grid on;
    plot(t, RefPlot.vx, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\dot{x}^d$');
    plot(t, M.vx, '-', 'Color', M.color, 'LineWidth', M.lw, 'DisplayName', M.name);
    ylabel('$\dot{x}$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');

    subplot(3,1,2); hold on; grid on;
    plot(t, RefPlot.vy, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\dot{y}^d$');
    plot(t, M.vy, '-', 'Color', M.color, 'LineWidth', M.lw, 'DisplayName', M.name);
    ylabel('$\dot{y}$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');

    subplot(3,1,3); hold on; grid on;
    plot(t, RefPlot.wz, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\omega_z^d$');
    plot(t, M.wz, '-', 'Color', M.color, 'LineWidth', M.lw, 'DisplayName', M.name);
    xlabel('Time [s]');
    ylabel('$\omega_z$ [rad/s]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    apply_format(PlotCfg);
end

function plot_single_height_roll_pitch(t, RefPlot, M, PlotCfg)
    figure;

    subplot(3,1,1); hold on; grid on;
    plot(t, RefPlot.pz, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$p_z^d$');
    plot(t, M.pz, '-', 'Color', M.color, 'LineWidth', M.lw, 'DisplayName', M.name);
    ylabel('Height [m]');
    legend('Interpreter','latex','Location','eastoutside');

    subplot(3,1,2); hold on; grid on;
    plot(t, RefPlot.roll, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\phi^d$');
    plot(t, M.roll, '-', 'Color', M.color, 'LineWidth', M.lw, 'DisplayName', M.name);
    ylabel('Roll $\phi$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    subplot(3,1,3); hold on; grid on;
    plot(t, RefPlot.pitch, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\theta^d$');
    plot(t, M.pitch, '-', 'Color', M.color, 'LineWidth', M.lw, 'DisplayName', M.name);
    xlabel('Time [s]');
    ylabel('Pitch [rad]');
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

function Ref = load_reference_raw(folder, t0)
    traj = readtable(fullfile(folder,'local_planner_reference_state.csv'));
    Ref.t = (traj.timestamp - t0)/1e9;

    Ref.px = traj.position_d_x;
    Ref.py = traj.position_d_y;
    Ref.pz = traj.position_d_z;

    Ref.vx = traj.velocity_d_x;
    Ref.vy = traj.velocity_d_y;
    Ref.vz = traj.velocity_d_z;

    Ref.wx = traj.omega_d_x;
    Ref.wy = traj.omega_d_y;
    Ref.wz = traj.omega_d_z;

    q = [traj.orientation_d_w, traj.orientation_d_x, traj.orientation_d_y, traj.orientation_d_z];
    eul = quat2eul(q);
    Ref.roll  = eul(:,3);
    Ref.pitch = eul(:,2);
    Ref.yaw   = eul(:,1);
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