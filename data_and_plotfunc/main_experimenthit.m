clear; clc;

%% ===================== Global Plot Configuration =====================
PlotCfg.fs = 30;
PlotCfg.fn = 'Times New Roman';

PlotCfg.c_ref   = [0.4 0.4 0.4];
PlotCfg.lw_ref  = 3.0;
PlotCfg.lw_line = 2.0;

% 统一显示窗口：相对局部突变时刻 t_hit
PlotCfg.t_win = [-0.3, 1.6];

%% ===================== Dataset Configuration =====================
folders = { ...
    './experiment_data/9kg_417_0', ...
    './experiment_data/12kg_417_0', ...
    './experiment_data/15kg_417_0', ...
    './experiment_data/rfmpc_9kg_418_0', ...
    './experiment_data/rfmpc_12kg_418_0'};

Num = numel(folders);

methods = {'Ours','Ours','Ours','RF-MPC','RF-MPC'};
masses  = [9, 12, 15, 9, 12];

% 这些区间是在"先做 start-time 对齐之后"的时间轴里定义的
search_windows = [ ...
     8, 14;   % 9kg_417_0
    93, 97;   % 12kg_417_0
     131, 136;   % 15kg_417_0 (fail)
     60, 64;   % rfmpc_9kg_418_0
    39, 45];  % rfmpc_12kg_418_0 (fail)

% 失败数据标记
fail_flags = [false, false, true, false, true];

% 每组失败数据各自的截断时间（相对 t_hit = 0）
fail_cutoff_times = [inf, inf, 0.29, inf, 0.58];

%% ===================== Alignment Parameters =====================
% -------- 先按你原始绘图函数做全局对齐 --------
dF_th = 60;
K = 1;
pre_shift = 10.0;

% -------- 再在局部区间内找 t_hit，并截取前1s后3s --------
t_pre  = 1.0;
t_post = 3.0;

dt_grid = 0.002;

%% ===================== Impact Momentum for Legend =====================
g = 9.81;
L = 0.5;              % 若摆长不同，请改这里
theta = deg2rad(30);  % 30 degree release angle

P_vals = masses .* sqrt(2 * g * L * (1 - cos(theta)));  % kg·m/s

names = cell(1, Num);
for i = 1:Num
    % names{i} = sprintf('%s, %d kg (%.2f kg$\\cdot$m/s)', ...
    %     methods{i}, masses(i), P_vals(i));
    names{i} = sprintf('%s(%d kg)', ...
        methods{i}, masses(i));
end

%% ===================== Colors and Line Styles =====================
% 按重量区分颜色
weight_color_map = containers.Map('KeyType','double','ValueType','any');
weight_color_map(9)  = [0.000, 0.447, 0.741];   % blue
weight_color_map(12) = [0.466, 0.674, 0.188];   % green
weight_color_map(15) = [0.850, 0.325, 0.098];   % red

% Ours: solid, RF-MPC: dashed
line_styles = {'-','-','-','--','--'};

%% ===================== Load, Align, Detect Local Hit, Crop =====================
S = cell(1, Num);

for i = 1:Num
    state_table = readtable(fullfile(folders{i}, 'leg_controller_robot_state_topic.csv'));
    t0_base = state_table.timestamp(1);

    S{i} = load_method_state_grf_raw(folders{i}, t0_base);

    % --------------------------------------------------
    % Step 1: 先按原始绘图函数做全局对齐
    % --------------------------------------------------
    idx0 = find_grf_start_index(S{i}, dF_th, K);

    t0_align = S{i}.grf_t(idx0) - pre_shift;
    t0_align = max(t0_align, 0);

    S{i} = shift_method_time(S{i}, t0_align);

    % --------------------------------------------------
    % Step 2: 只在给定区间里找局部突变时刻 t_hit
    % --------------------------------------------------
    t1_search = search_windows(i,1);
    t2_search = search_windows(i,2);

    idx_hit = find_grf_start_index_in_window(S{i}, dF_th, K, t1_search, t2_search);
    t_hit = S{i}.grf_t(idx_hit);

    % --------------------------------------------------
    % Step 3: 截取 t_hit 前1s、后3s
    % --------------------------------------------------
    t1_crop = t_hit - t_pre;
    t2_crop = t_hit + t_post;
    S{i} = crop_struct_time_window(S{i}, t1_crop, t2_crop);

    % --------------------------------------------------
    % Step 4: 把 t_hit 平移到 0
    % --------------------------------------------------
    S{i} = shift_struct_by_time(S{i}, t_hit);
end

%% ===================== Common Timeline =====================
t_common = (-t_pre:dt_grid:t_post)';

%% ===================== Interpolate onto Common Timeline =====================
M = cell(1, Num);
RefPlot = struct();

for i = 1:Num
    M{i}.name  = names{i};
    M{i}.color = weight_color_map(masses(i));
    M{i}.lw    = PlotCfg.lw_line;
    M{i}.ls    = line_styles{i};

    % measured states
    M{i}.roll  = interp1(S{i}.t, S{i}.roll,  t_common, 'linear', NaN);
    M{i}.pitch = interp1(S{i}.t, S{i}.pitch, t_common, 'linear', NaN);
    M{i}.yaw   = interp1(S{i}.t, S{i}.yaw,   t_common, 'linear', NaN);

    M{i}.vx    = interp1(S{i}.t, S{i}.vx,    t_common, 'linear', NaN);
    M{i}.vy    = interp1(S{i}.t, S{i}.vy,    t_common, 'linear', NaN);
    M{i}.vz    = interp1(S{i}.t, S{i}.vz,    t_common, 'linear', NaN);

    % GRF
    M{i}.grf0z = interp1(S{i}.grf_t, S{i}.grf0z, t_common, 'linear', NaN);
    M{i}.grf1z = interp1(S{i}.grf_t, S{i}.grf1z, t_common, 'linear', NaN);
    M{i}.grf2z = interp1(S{i}.grf_t, S{i}.grf2z, t_common, 'linear', NaN);
    M{i}.grf3z = interp1(S{i}.grf_t, S{i}.grf3z, t_common, 'linear', NaN);

    % 失败数据：在指定时刻后截断
    if fail_flags(i)
        invalid_idx = t_common > fail_cutoff_times(i);

        M{i}.roll(invalid_idx)  = NaN;
        M{i}.pitch(invalid_idx) = NaN;
        M{i}.yaw(invalid_idx)   = NaN;

        M{i}.vx(invalid_idx)    = NaN;
        M{i}.vy(invalid_idx)    = NaN;
        M{i}.vz(invalid_idx)    = NaN;

        M{i}.grf0z(invalid_idx) = NaN;
        M{i}.grf1z(invalid_idx) = NaN;
        M{i}.grf2z(invalid_idx) = NaN;
        M{i}.grf3z(invalid_idx) = NaN;
    end
end

%% ===================== Reference =====================
RefPlot.roll  = zeros(size(t_common));
RefPlot.pitch = zeros(size(t_common));
RefPlot.yaw   = zeros(size(t_common));

RefPlot.vx    = zeros(size(t_common));
RefPlot.vy    = zeros(size(t_common));
RefPlot.vz    = zeros(size(t_common));

%% ===================== Plots =====================
plot_compare_velocity(t_common, RefPlot, M, PlotCfg, fail_flags);
plot_compare_attitude(t_common, RefPlot, M, PlotCfg, fail_flags);
% plot_compare_grf(t_common, M, PlotCfg, fail_flags);

%% ===================== Plot Functions =====================

function plot_compare_velocity(t, RefPlot, M, PlotCfg, fail_flags)
    figure('Name', 'Velocity Tracking Under Impacts', ...
           'Position', [100, 100, 800, 1000]);

    Num = length(M);

    % vx
    subplot(3,1,1); hold on; grid on;
    plot(t, RefPlot.vx, '--', 'Color', PlotCfg.c_ref, ...
        'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\dot{x}^d$');
    for i = 1:Num
        plot(t, M{i}.vx, 'LineStyle', M{i}.ls, ...
            'Color', M{i}.color, 'LineWidth', M{i}.lw, ...
            'DisplayName', M{i}.name);

        if fail_flags(i)
            valid_idx = find(~isnan(M{i}.vx), 1, 'last');
            if ~isempty(valid_idx)
                text(t(valid_idx), M{i}.vx(valid_idx), ...
                    '$\times$', ...
                    'Color', M{i}.color, ...
                    'FontSize', PlotCfg.fs * 0.8, ...
                    'Interpreter', 'latex', ...
                    'HorizontalAlignment', 'left', ...
                    'VerticalAlignment', 'bottom');
            end
        end
    end
    xline(0, ':k', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    xlim([PlotCfg.t_win(1), PlotCfg.t_win(2)]);
    ylim([-0.65, 0.25]);
    ylabel('$\dot{x}$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');

    % vy
    subplot(3,1,2); hold on; grid on;
    plot(t, RefPlot.vy, '--', 'Color', PlotCfg.c_ref, ...
        'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\dot{y}^d$');
    for i = 1:Num
        plot(t, M{i}.vy, 'LineStyle', M{i}.ls, ...
            'Color', M{i}.color, 'LineWidth', M{i}.lw, ...
            'DisplayName', M{i}.name);

        if fail_flags(i)
            valid_idx = find(~isnan(M{i}.vy), 1, 'last');
            if ~isempty(valid_idx)
                text(t(valid_idx), M{i}.vy(valid_idx), ...
                    '$\times$', ...
                    'Color', M{i}.color, ...
                    'FontSize', PlotCfg.fs * 0.8, ...
                    'Interpreter', 'latex', ...
                    'HorizontalAlignment', 'left', ...
                    'VerticalAlignment', 'bottom');
            end
        end
    end
    xline(0, ':k', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    xlim([PlotCfg.t_win(1), PlotCfg.t_win(2)]);
    ylim([-1, 0.5]);
    ylabel('$\dot{y}$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');

    % vz
    subplot(3,1,3); hold on; grid on;
    plot(t, RefPlot.vz, '--', 'Color', PlotCfg.c_ref, ...
        'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\dot{z}^d$');
    for i = 1:Num
        plot(t, M{i}.vz, 'LineStyle', M{i}.ls, ...
            'Color', M{i}.color, 'LineWidth', M{i}.lw, ...
            'DisplayName', M{i}.name);

        if fail_flags(i)
            valid_idx = find(~isnan(M{i}.vz), 1, 'last');
            if ~isempty(valid_idx)
                text(t(valid_idx), M{i}.vz(valid_idx), ...
                    '$\times$', ...
                    'Color', M{i}.color, ...
                    'FontSize', PlotCfg.fs * 0.8, ...
                    'Interpreter', 'latex', ...
                    'HorizontalAlignment', 'left', ...
                    'VerticalAlignment', 'bottom');
            end
        end
    end
    xline(0, ':k', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    xlim([PlotCfg.t_win(1), PlotCfg.t_win(2)]);
    ylim([-1.5, 0.5]);
    xlabel('Time [s]', 'Interpreter','latex');
    ylabel('$\dot{z}$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');

    apply_format(PlotCfg);
end

function plot_compare_attitude(t, RefPlot, M, PlotCfg, fail_flags)
    figure('Name', 'Orientation Tracking Under Impacts', ...
           'Position', [950, 100, 800, 1000]);

    Num = length(M);

    % roll
    subplot(3,1,1); hold on; grid on;
    plot(t, RefPlot.roll, '--', 'Color', PlotCfg.c_ref, ...
        'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\phi^d$');
    for i = 1:Num
        plot(t, M{i}.roll, 'LineStyle', M{i}.ls, ...
            'Color', M{i}.color, 'LineWidth', M{i}.lw, ...
            'DisplayName', M{i}.name);

        if fail_flags(i)
            valid_idx = find(~isnan(M{i}.roll), 1, 'last');
            if ~isempty(valid_idx)
                text(t(valid_idx), M{i}.roll(valid_idx), ...
                    '$\times$ (Failed)', ...
                    'Color', M{i}.color, ...
                    'FontSize', PlotCfg.fs * 0.8, ...
                    'Interpreter', 'latex', ...
                    'HorizontalAlignment', 'left', ...
                    'VerticalAlignment', 'bottom');
            end
        end
    end
    xline(0, ':k', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    xlim([PlotCfg.t_win(1), PlotCfg.t_win(2)]);
    ylim([-0.3, 1.6]);
    ylabel('Roll $\phi$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    % pitch
    subplot(3,1,2); hold on; grid on;
    plot(t, RefPlot.pitch, '--', 'Color', PlotCfg.c_ref, ...
        'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\theta^d$');
    for i = 1:Num
        plot(t, M{i}.pitch, 'LineStyle', M{i}.ls, ...
            'Color', M{i}.color, 'LineWidth', M{i}.lw, ...
            'DisplayName', M{i}.name);

        if fail_flags(i)
            valid_idx = find(~isnan(M{i}.pitch), 1, 'last');
            if ~isempty(valid_idx)
                text(t(valid_idx), M{i}.pitch(valid_idx), ...
                    '$\times$', ...
                    'Color', M{i}.color, ...
                    'FontSize', PlotCfg.fs * 0.8, ...
                    'Interpreter', 'latex', ...
                    'HorizontalAlignment', 'left', ...
                    'VerticalAlignment', 'bottom');
            end
        end
    end
    xline(0, ':k', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    xlim([PlotCfg.t_win(1), PlotCfg.t_win(2)]);
    ylim([-0.4, 0.3]);
    ylabel('Pitch $\theta$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    % yaw
    subplot(3,1,3); hold on; grid on;
    plot(t, RefPlot.yaw, '--', 'Color', PlotCfg.c_ref, ...
        'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\psi^d$');
    for i = 1:Num
        plot(t, M{i}.yaw, 'LineStyle', M{i}.ls, ...
            'Color', M{i}.color, 'LineWidth', M{i}.lw, ...
            'DisplayName', M{i}.name);

        if fail_flags(i)
            valid_idx = find(~isnan(M{i}.yaw), 1, 'last');
            if ~isempty(valid_idx)
                text(t(valid_idx), M{i}.yaw(valid_idx), ...
                    '$\times$', ...
                    'Color', M{i}.color, ...
                    'FontSize', PlotCfg.fs * 0.8, ...
                    'Interpreter', 'latex', ...
                    'HorizontalAlignment', 'left', ...
                    'VerticalAlignment', 'bottom');
            end
        end
    end
    xline(0, ':k', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    xlim([PlotCfg.t_win(1), PlotCfg.t_win(2)]);
    ylim([-0.5, 0.3]);
    xlabel('Time [s]', 'Interpreter','latex');
    ylabel('Yaw $\psi$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    apply_format(PlotCfg);
end

function plot_compare_grf(t, M, PlotCfg, fail_flags)
    figure('Name', 'GRF Comparison', ...
           'Position', [500, 120, 900, 700]);

    Num = length(M);

    % Front
    subplot(2,1,1); hold on; grid on;
    for i = 1:Num
        plot(t, M{i}.grf0z, 'LineStyle', M{i}.ls, ...
            'Color', M{i}.color, 'LineWidth', M{i}.lw, ...
            'DisplayName', ['FL - ' M{i}.name]);
        plot(t, M{i}.grf1z, ':', ...
            'Color', M{i}.color, 'LineWidth', M{i}.lw, ...
            'DisplayName', ['FR - ' M{i}.name]);

        if fail_flags(i)
            valid_idx = find(~isnan(M{i}.grf0z), 1, 'last');
            if ~isempty(valid_idx)
                text(t(valid_idx), M{i}.grf0z(valid_idx), ...
                    '$\times$ (Failed)', ...
                    'Color', M{i}.color, ...
                    'FontSize', PlotCfg.fs * 0.8, ...
                    'Interpreter', 'latex', ...
                    'HorizontalAlignment', 'left', ...
                    'VerticalAlignment', 'bottom');
            end
        end
    end
    xline(0, ':k', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    xlim([PlotCfg.t_win(1), PlotCfg.t_win(2)]);
    ylabel('Front GRF [N]');
    legend('Location','eastoutside');

    % Rear
    subplot(2,1,2); hold on; grid on;
    for i = 1:Num
        plot(t, M{i}.grf2z, 'LineStyle', M{i}.ls, ...
            'Color', M{i}.color, 'LineWidth', M{i}.lw, ...
            'DisplayName', ['RL - ' M{i}.name]);
        plot(t, M{i}.grf3z, ':', ...
            'Color', M{i}.color, 'LineWidth', M{i}.lw, ...
            'DisplayName', ['RR - ' M{i}.name]);

        if fail_flags(i)
            valid_idx = find(~isnan(M{i}.grf2z), 1, 'last');
            if ~isempty(valid_idx)
                text(t(valid_idx), M{i}.grf2z(valid_idx), ...
                    '$\times$ (Failed)', ...
                    'Color', M{i}.color, ...
                    'FontSize', PlotCfg.fs * 0.8, ...
                    'Interpreter', 'latex', ...
                    'HorizontalAlignment', 'left', ...
                    'VerticalAlignment', 'bottom');
            end
        end
    end
    xline(0, ':k', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    xlim([PlotCfg.t_win(1), PlotCfg.t_win(2)]);
    xlabel('Time [s]', 'Interpreter','latex');
    ylabel('Rear GRF [N]');
    legend('Location','eastoutside');

    apply_format(PlotCfg);
end

%% ===================== Utility Functions =====================

function idx0 = find_grf_start_index(S, dF_th, K)
    F = [S.grf0z(:), S.grf1z(:), S.grf2z(:), S.grf3z(:)];
    dF = diff(F, 1, 1);
    dF_norm = sqrt(sum(dF.^2, 2));
    flag = dF_norm > dF_th;

    idx0 = NaN;
    for i = 1:(numel(flag)-K+1)
        if all(flag(i:i+K-1))
            idx0 = i + 1;
            break;
        end
    end

    if isnan(idx0)
        idx0 = 1;
        warning('No GRF jump larger than threshold was found. Use first sample as global start.');
    end
end

function idx_hit = find_grf_start_index_in_window(S, dF_th, K, t1, t2)
    F = [S.grf0z(:), S.grf1z(:), S.grf2z(:), S.grf3z(:)];
    dF = diff(F, 1, 1);
    dF_norm = sqrt(sum(dF.^2, 2));

    t_mid = S.grf_t(2:end);
    valid = (t_mid >= t1) & (t_mid <= t2);
    flag = (dF_norm > dF_th) & valid;

    idx_hit = NaN;
    for i = 1:(numel(flag)-K+1)
        if all(flag(i:i+K-1))
            idx_hit = i + 1;
            break;
        end
    end

    if isnan(idx_hit)
        error('No local GRF jump found in the specified window [%.2f, %.2f] s.', t1, t2);
    end
end

function S2 = shift_method_time(S, t0_align)
    S2 = S;
    S2.t     = S.t     - t0_align;
    S2.grf_t = S.grf_t - t0_align;
end

function S2 = shift_struct_by_time(S, t0)
    S2 = S;
    S2.t     = S.t     - t0;
    S2.grf_t = S.grf_t - t0;
end

function S2 = crop_struct_time_window(S, t1, t2)
    S2 = S;

    idx_state = (S.t >= t1) & (S.t <= t2);
    S2.t     = S.t(idx_state);
    S2.px    = S.px(idx_state);
    S2.py    = S.py(idx_state);
    S2.pz    = S.pz(idx_state);
    S2.vx    = S.vx(idx_state);
    S2.vy    = S.vy(idx_state);
    S2.vz    = S.vz(idx_state);
    S2.wx    = S.wx(idx_state);
    S2.wy    = S.wy(idx_state);
    S2.wz    = S.wz(idx_state);
    S2.roll  = S.roll(idx_state);
    S2.pitch = S.pitch(idx_state);
    S2.yaw   = S.yaw(idx_state);

    idx_grf = (S.grf_t >= t1) & (S.grf_t <= t2);
    S2.grf_t = S.grf_t(idx_grf);
    S2.grf0z = S.grf0z(idx_grf);
    S2.grf1z = S.grf1z(idx_grf);
    S2.grf2z = S.grf2z(idx_grf);
    S2.grf3z = S.grf3z(idx_grf);
end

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









% clear; clc;
% 
% PlotCfg.fs = 22;
% PlotCfg.fn = 'Times New Roman';
% 
% % ================= Config =================
% folders = { ...
%     './experiment_data/9kg_417_0', ...
%     './experiment_data/12kg_417_0', ...
%     './experiment_data/15kg_417_0', ...
%     './experiment_data/rfmpc_9kg_418_0', ...
%     './experiment_data/rfmpc_12kg_418_0'};
% 
% Num = numel(folders);
% 
% methods = {'Ours','Ours','Ours','RF-MPC','RF-MPC'};
% masses  = [9, 12, 15, 9, 12];
% 
% % 这些区间是在"先做 start-time 对齐之后"的时间轴里定义的
% search_windows = [ ...
%      8, 14;   % 9kg_417_0
%     53, 58;   % 12kg_417_0
%      7, 11;   % 15kg_417_0
%      8, 13;   % rfmpc_9kg_418_0
%     39, 45];  % rfmpc_12kg_418_0
% 
% % ---------------- 原始全局对齐参数 ----------------
% dF_th = 80;
% K = 1;
% pre_shift = 10.0;
% 
% % ---------------- 局部事件窗口 ----------------
% t_pre  = 1.0;   % t_hit前1s
% t_post = 3.0;   % t_hit后3s
% 
% dt_grid = 0.002;
% 
% % ================= 冲量图例 =================
% g = 9.81;
% L = 0.5;              % 若摆长不同，请改这里
% theta = deg2rad(30);  % 30度
% 
% P_vals = masses .* sqrt(2 * g * L * (1 - cos(theta)));  % kg·m/s
% 
% names = cell(1, Num);
% for i = 1:Num
%     names{i} = sprintf('%s, %d kg (%.2f kg$\\cdot$m/s)', ...
%         methods{i}, masses(i), P_vals(i));
% end
% 
% % ================= 配色：按重量区分 =================
% weight_color_map = containers.Map('KeyType','double','ValueType','any');
% weight_color_map(9)  = [0.000, 0.447, 0.741];   % blue
% weight_color_map(12) = [0.466, 0.674, 0.188];   % green
% weight_color_map(15) = [0.850, 0.325, 0.098];   % red
% 
% PlotCfg.c_ref   = [0.4 0.4 0.4];
% PlotCfg.lw_ref  = 3.0;
% PlotCfg.lw_line = 2.5;
% 
% % Ours 实线，RF-MPC 虚线
% line_styles = {'-','-','-','--','--'};
% 
% % ================= Load, global align, local detect, crop =================
% S = cell(1, Num);
% 
% for i = 1:Num
%     state_table = readtable(fullfile(folders{i}, 'leg_controller_robot_state_topic.csv'));
%     t0_base = state_table.timestamp(1);
% 
%     S{i} = load_method_state_grf_raw(folders{i}, t0_base);
% 
%     % --------------------------------------------------
%     % Step 1: 先按照你原始绘图函数的方式做全局 start time 对齐
%     % --------------------------------------------------
%     idx0 = find_grf_start_index(S{i}, dF_th, K);
% 
%     t0_align = S{i}.grf_t(idx0) - pre_shift;
%     t0_align = max(t0_align, 0);
% 
%     S{i} = shift_method_time(S{i}, t0_align);
% 
%     % --------------------------------------------------
%     % Step 2: 只在你给定的区间里，再检测局部突变时刻 t_hit
%     % --------------------------------------------------
%     t1_search = search_windows(i,1);
%     t2_search = search_windows(i,2);
% 
%     idx_hit = find_grf_start_index_in_window(S{i}, dF_th, K, t1_search, t2_search);
%     t_hit = S{i}.grf_t(idx_hit);
% 
%     % --------------------------------------------------
%     % Step 3: 以 t_hit 为中心，截取前1s、后3s
%     % --------------------------------------------------
%     t1_crop = t_hit - t_pre;
%     t2_crop = t_hit + t_post;
%     S{i} = crop_struct_time_window(S{i}, t1_crop, t2_crop);
% 
%     % --------------------------------------------------
%     % Step 4: 把 t_hit 平移到 0
%     % --------------------------------------------------
%     S{i} = shift_struct_by_time(S{i}, t_hit);
% end
% 
% % ================= 公共时间轴 =================
% t_common = (-t_pre:dt_grid:t_post)';
% 
% % ================= Interpolate =================
% M = cell(1,Num);
% RefPlot = struct();
% 
% for i = 1:Num
%     M{i}.name  = names{i};
%     M{i}.color = weight_color_map(masses(i));
%     M{i}.lw    = PlotCfg.lw_line;
%     M{i}.ls    = line_styles{i};
% 
%     M{i}.roll  = interp1(S{i}.t, S{i}.roll,  t_common, 'linear', NaN);
%     M{i}.pitch = interp1(S{i}.t, S{i}.pitch, t_common, 'linear', NaN);
%     M{i}.yaw   = interp1(S{i}.t, S{i}.yaw,   t_common, 'linear', NaN);
% 
%     M{i}.vx    = interp1(S{i}.t, S{i}.vx,    t_common, 'linear', NaN);
%     M{i}.vy    = interp1(S{i}.t, S{i}.vy,    t_common, 'linear', NaN);
%     M{i}.vz    = interp1(S{i}.t, S{i}.vz,    t_common, 'linear', NaN);
% 
%     M{i}.grf0z = interp1(S{i}.grf_t, S{i}.grf0z, t_common, 'linear', NaN);
%     M{i}.grf1z = interp1(S{i}.grf_t, S{i}.grf1z, t_common, 'linear', NaN);
%     M{i}.grf2z = interp1(S{i}.grf_t, S{i}.grf2z, t_common, 'linear', NaN);
%     M{i}.grf3z = interp1(S{i}.grf_t, S{i}.grf3z, t_common, 'linear', NaN);
% end
% 
% % ================= 人工参考 =================
% RefPlot.roll  = zeros(size(t_common));
% RefPlot.pitch = zeros(size(t_common));
% RefPlot.yaw   = zeros(size(t_common));
% 
% RefPlot.vx    = zeros(size(t_common));
% RefPlot.vy    = zeros(size(t_common));
% RefPlot.vz    = zeros(size(t_common));
% 
% % ================= Plots =================
% plot_compare_velocity(t_common, RefPlot, M, PlotCfg);
% plot_compare_attitude(t_common, RefPlot, M, PlotCfg);
% plot_compare_grf(t_common, M, PlotCfg);
% 
% %% ===================== Plot functions =====================
% 
% function plot_compare_velocity(t, RefPlot, M, PlotCfg)
%     figure('Name','Velocity Comparison','Color','w');
% 
%     labels = {'$v_x$ [m/s]', '$v_y$ [m/s]', '$v_z$ [m/s]'};
%     ref_fields = {'vx','vy','vz'};
%     meas_fields = {'vx','vy','vz'};
% 
%     for s = 1:3
%         subplot(3,1,s); hold on; grid on;
% 
%         plot(t, RefPlot.(ref_fields{s}), '--', ...
%             'Color', PlotCfg.c_ref, ...
%             'LineWidth', PlotCfg.lw_ref, ...
%             'DisplayName', 'Reference');
% 
%         for i = 1:numel(M)
%             plot(t, M{i}.(meas_fields{s}), ...
%                 'LineStyle', M{i}.ls, ...
%                 'Color', M{i}.color, ...
%                 'LineWidth', M{i}.lw, ...
%                 'DisplayName', M{i}.name);
%         end
% 
%         xline(0, ':k', 'LineWidth', 1.2, 'HandleVisibility', 'off');
%         ylabel(labels{s}, 'Interpreter','latex');
%         if s == 3
%             xlabel('Time relative to local impact $t_{hit}$ [s]', 'Interpreter','latex');
%         end
%         legend('Interpreter','latex','Location','eastoutside');
%     end
% 
%     apply_format(PlotCfg);
% end
% 
% function plot_compare_attitude(t, RefPlot, M, PlotCfg)
%     figure('Name','Attitude Comparison','Color','w');
% 
%     labels = {'Roll $\phi$ [rad]', 'Pitch $\theta$ [rad]', 'Yaw $\psi$ [rad]'};
%     ref_fields = {'roll','pitch','yaw'};
%     meas_fields = {'roll','pitch','yaw'};
% 
%     for s = 1:3
%         subplot(3,1,s); hold on; grid on;
% 
%         plot(t, RefPlot.(ref_fields{s}), '--', ...
%             'Color', PlotCfg.c_ref, ...
%             'LineWidth', PlotCfg.lw_ref, ...
%             'DisplayName', 'Reference');
% 
%         for i = 1:numel(M)
%             plot(t, M{i}.(meas_fields{s}), ...
%                 'LineStyle', M{i}.ls, ...
%                 'Color', M{i}.color, ...
%                 'LineWidth', M{i}.lw, ...
%                 'DisplayName', M{i}.name);
%         end
% 
%         xline(0, ':k', 'LineWidth', 1.2, 'HandleVisibility', 'off');
%         ylabel(labels{s}, 'Interpreter','latex');
%         if s == 3
%             xlabel('Time relative to local impact $t_{hit}$ [s]', 'Interpreter','latex');
%         end
%         legend('Interpreter','latex','Location','eastoutside');
%     end
% 
%     apply_format(PlotCfg);
% end
% 
% function plot_compare_grf(t, M, PlotCfg)
%     figure('Name','GRF Comparison','Color','w');
% 
%     subplot(2,1,1); hold on; grid on;
%     for i = 1:numel(M)
%         plot(t, M{i}.grf0z, ...
%             'LineStyle', M{i}.ls, ...
%             'Color', M{i}.color, ...
%             'LineWidth', M{i}.lw, ...
%             'DisplayName', ['FL - ' M{i}.name]);
%         plot(t, M{i}.grf1z, ...
%             'LineStyle', ':', ...
%             'Color', M{i}.color, ...
%             'LineWidth', M{i}.lw, ...
%             'DisplayName', ['FR - ' M{i}.name]);
%     end
%     xline(0, ':k', 'LineWidth', 1.2, 'HandleVisibility', 'off');
%     ylabel('Front GRF [N]');
%     legend('Location','eastoutside');
% 
%     subplot(2,1,2); hold on; grid on;
%     for i = 1:numel(M)
%         plot(t, M{i}.grf2z, ...
%             'LineStyle', M{i}.ls, ...
%             'Color', M{i}.color, ...
%             'LineWidth', M{i}.lw, ...
%             'DisplayName', ['RL - ' M{i}.name]);
%         plot(t, M{i}.grf3z, ...
%             'LineStyle', ':', ...
%             'Color', M{i}.color, ...
%             'LineWidth', M{i}.lw, ...
%             'DisplayName', ['RR - ' M{i}.name]);
%     end
%     xline(0, ':k', 'LineWidth', 1.2, 'HandleVisibility', 'off');
%     xlabel('Time relative to local impact $t_{hit}$ [s]', 'Interpreter','latex');
%     ylabel('Rear GRF [N]');
%     legend('Location','eastoutside');
% 
%     apply_format(PlotCfg);
% end
% 
% %% ===================== Utility functions =====================
% 
% function idx0 = find_grf_start_index(S, dF_th, K)
%     F = [S.grf0z(:), S.grf1z(:), S.grf2z(:), S.grf3z(:)];
%     dF = diff(F, 1, 1);
%     dF_norm = sqrt(sum(dF.^2, 2));
%     flag = dF_norm > dF_th;
% 
%     idx0 = NaN;
%     for i = 1:(numel(flag)-K+1)
%         if all(flag(i:i+K-1))
%             idx0 = i + 1;
%             break;
%         end
%     end
% 
%     if isnan(idx0)
%         idx0 = 1;
%         warning('No GRF jump larger than threshold was found. Use first sample as global start.');
%     end
% end
% 
% function idx_hit = find_grf_start_index_in_window(S, dF_th, K, t1, t2)
%     F = [S.grf0z(:), S.grf1z(:), S.grf2z(:), S.grf3z(:)];
%     dF = diff(F, 1, 1);
%     dF_norm = sqrt(sum(dF.^2, 2));
% 
%     t_mid = S.grf_t(2:end);  % diff后的时间对应原序列第2个点开始
%     valid = (t_mid >= t1) & (t_mid <= t2);
%     flag = (dF_norm > dF_th) & valid;
% 
%     idx_hit = NaN;
%     for i = 1:(numel(flag)-K+1)
%         if all(flag(i:i+K-1))
%             idx_hit = i + 1;
%             break;
%         end
%     end
% 
%     if isnan(idx_hit)
%         error('No local GRF jump found in the specified window [%.2f, %.2f] s.', t1, t2);
%     end
% end
% 
% function S2 = shift_method_time(S, t0_align)
%     S2 = S;
%     S2.t     = S.t     - t0_align;
%     S2.grf_t = S.grf_t - t0_align;
% end
% 
% function S2 = shift_struct_by_time(S, t0)
%     S2 = S;
%     S2.t     = S.t     - t0;
%     S2.grf_t = S.grf_t - t0;
% end
% 
% function S2 = crop_struct_time_window(S, t1, t2)
%     S2 = S;
% 
%     idx_state = (S.t >= t1) & (S.t <= t2);
%     S2.t     = S.t(idx_state);
%     S2.px    = S.px(idx_state);
%     S2.py    = S.py(idx_state);
%     S2.pz    = S.pz(idx_state);
%     S2.vx    = S.vx(idx_state);
%     S2.vy    = S.vy(idx_state);
%     S2.vz    = S.vz(idx_state);
%     S2.wx    = S.wx(idx_state);
%     S2.wy    = S.wy(idx_state);
%     S2.wz    = S.wz(idx_state);
%     S2.roll  = S.roll(idx_state);
%     S2.pitch = S.pitch(idx_state);
%     S2.yaw   = S.yaw(idx_state);
% 
%     idx_grf = (S.grf_t >= t1) & (S.grf_t <= t2);
%     S2.grf_t = S.grf_t(idx_grf);
%     S2.grf0z = S.grf0z(idx_grf);
%     S2.grf1z = S.grf1z(idx_grf);
%     S2.grf2z = S.grf2z(idx_grf);
%     S2.grf3z = S.grf3z(idx_grf);
% end
% 
% function apply_format(PlotCfg)
%     ax_list = findobj(gcf, 'Type', 'axes');
%     for i = 1:length(ax_list)
%         set(ax_list(i), ...
%             'FontSize', PlotCfg.fs, ...
%             'FontName', PlotCfg.fn, ...
%             'Box', 'on', ...
%             'LineWidth', 1.0, ...
%             'XColor', 'k', ...
%             'YColor', 'k');
% 
%         lgd = legend(ax_list(i));
%         if ~isempty(lgd)
%             set(lgd, 'FontSize', PlotCfg.fs * 0.75, 'Box', 'off');
%         end
%     end
% end
% 
% function S = load_method_state_grf_raw(folder, t0)
%     state = readtable(fullfile(folder,'leg_controller_robot_state_topic.csv'));
%     grf   = readtable(fullfile(folder,'leg_controller_grf_array.csv'));
% 
%     S.t = (state.timestamp - t0)/1e9;
% 
%     S.px = state.position_x;
%     S.py = state.position_y;
%     S.pz = state.position_z;
% 
%     S.vx = state.velocity_x;
%     S.vy = state.velocity_y;
%     S.vz = state.velocity_z;
% 
%     S.wx = state.omega_x;
%     S.wy = state.omega_y;
%     S.wz = state.omega_z;
% 
%     q = [state.orientation_w, state.orientation_x, state.orientation_y, state.orientation_z];
%     eul = quat2eul(q);
%     S.roll  = eul(:,3);
%     S.pitch = eul(:,2);
%     S.yaw   = eul(:,1);
% 
%     S.grf_t = (grf.timestamp - t0)/1e9;
%     S.grf0z = grf.grf_0_z;
%     S.grf1z = grf.grf_1_z;
%     S.grf2z = grf.grf_2_z;
%     S.grf3z = grf.grf_3_z;
% end