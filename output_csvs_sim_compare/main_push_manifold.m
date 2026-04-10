clear; clc;
PlotCfg.fs = 20;   % 字号 
PlotCfg.fn = 'Times New Roman';

% ---------------- Config (视觉配置) ----------------
folders = { './manifoldmpc_sim_push_0d8/', ...
            './manifoldmpc_sim_push/', ...
            './manifoldmpc_sim_push_1d2/', ...
            './manifoldmpc_sim_push_1d4/'};
% folders = {'./RFMPC_sin'};
Num = numel(folders);

% ================= 计算冲击动量 P 与 图例命名 =================
m_o = 19.0; % kg
L = 0.5;    % m
g = 9.81;   % m/s^2
thetas = [0.8, 1.0, 1.2, 1.4]; % 对应的摆角 (rad)

% 依据公式 P = m_o * sqrt(2*g*L*(1 - cos(theta))) 计算
P_vals = m_o .* sqrt(2 .* g .* L .* (1 - cos(thetas)));

% 自动生成带有 LaTeX 格式的图例名字 (去掉 P=，更简洁专业)
names = cell(1, Num);
for i = 1:Num
    names{i} = sprintf('%.1f kg$\\cdot$m/s', P_vals(i));
end

% 配置渐变配色: 科技蓝 -> 森林绿 -> 警告黄 -> 极限红
PlotCfg.colors = [
    0.000, 0.447, 0.741;  % Blue (0.8 rad)
    0.466, 0.674, 0.188;  % Green (1.0 rad)
    0.929, 0.694, 0.125;  % Yellow (1.2 rad)
    0.850, 0.325, 0.098   % Red (1.4 rad) - Failed
];

PlotCfg.c_ref   = [0.4 0.4 0.4]; % 参考轨迹: 深灰色
PlotCfg.lw_ref  = 3.0; % 参考线宽
PlotCfg.lw_line = 2.0; % 数据线宽

% xlim与截断时间
PlotCfg.t_win = [0.5, 2.5];
fail_cutoff_time = 1.2; % 【核心参数】失败数据的画图截断时间 (相对受击瞬间t=0)。你可以根据发散的时刻自己微调。

v_th = 0.02;     
K    = 1;        
dt_grid = 0.002; 
t_max_cap = inf; 
use_window = true;
push_th = 0.05; 

% ---------------- Load, find push-start, shift time ----------------
S = cell(1,Num);      
Ref = cell(1,Num);    
t_end_each = nan(1,Num);

for i = 1:Num
    state_table = readtable(fullfile(folders{i}, 'leg_controller_robot_state_topic.csv'));
    t0_base = state_table.timestamp(1);
    
    Ref{i} = load_reference_raw(folders{i}, t0_base); 
    S{i}   = load_method_state_grf_raw(folders{i}, t0_base); 
    
    idx_push = find_push_start_index(S{i}, push_th)-500; 
    
    if isnan(idx_push)
        warning(['在 ', names{i}, ' 的数据中未检测到大于 ', num2str(push_th), ' m/s 的速度突变！']);
        t0_align = S{i}.t(1); 
    else
        t0_align = S{i}.t(idx_push);
    end
    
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
    M{i}.color = PlotCfg.colors(i, :);
    M{i}.lw    = PlotCfg.lw_line;
    
    % measured
    M{i}.roll  = interp1(S{i}.t, S{i}.roll, t_grid, 'linear', NaN);
    M{i}.pitch = interp1(S{i}.t, S{i}.pitch, t_grid, 'linear', NaN);
    M{i}.yaw   = interp1(S{i}.t, S{i}.yaw, t_grid, 'linear', NaN);
    M{i}.vx    = interp1(S{i}.t, S{i}.vx, t_grid, 'linear', NaN);
    M{i}.vy    = interp1(S{i}.t, S{i}.vy, t_grid, 'linear', NaN);
    M{i}.vz    = interp1(S{i}.t, S{i}.vz, t_grid, 'linear', NaN);
    
    % 【新功能：强制截断最后一组失败发散的数据】
    if i == Num
        invalid_idx = t_grid > fail_cutoff_time;
        M{i}.roll(invalid_idx)  = NaN;
        M{i}.pitch(invalid_idx) = NaN;
        M{i}.yaw(invalid_idx)   = NaN;
        M{i}.vx(invalid_idx)    = NaN;
        M{i}.vy(invalid_idx)    = NaN;
        M{i}.vz(invalid_idx)    = NaN;
    end
    
    % reference
    M{i}.roll_d  = interp1(Ref{i}.t, Ref{i}.roll, t_grid, 'linear', NaN);
    M{i}.pitch_d = interp1(Ref{i}.t, Ref{i}.pitch, t_grid, 'linear', NaN);
    M{i}.yaw_d   = interp1(Ref{i}.t, Ref{i}.yaw, t_grid, 'linear', NaN);
    M{i}.vx_d    = interp1(Ref{i}.t, Ref{i}.vx, t_grid, 'linear', NaN);
    M{i}.vy_d    = interp1(Ref{i}.t, Ref{i}.vy, t_grid, 'linear', NaN);
    M{i}.vz_d    = interp1(Ref{i}.t, Ref{i}.vz, t_grid, 'linear', NaN);
end

% Extract Reference Plot structure (Using the first dataset as common reference)
RefPlot.roll  = M{1}.roll_d;
RefPlot.pitch = M{1}.pitch_d;
RefPlot.yaw   = M{1}.yaw_d;
RefPlot.vx    = M{1}.vx_d;
RefPlot.vy    = M{1}.vy_d;
RefPlot.vz    = M{1}.vz_d;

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
plot_compare_xyz_dot(t_plot, RefPlot, M, PlotCfg);                 
plot_compare_oritation(t_plot, RefPlot, M, PlotCfg);      
plot_compare_normalized_error(t_plot, RefPlot, M, PlotCfg); % 恢复综合误差图

% ===================== 重新设计的画图函数 =====================

function plot_compare_xyz_dot(t, RefPlot, M, PlotCfg)
    figure('Name', 'Velocity Tracking Under Impacts', 'Position', [100, 100, 800, 1000]);
    Num = length(M);
    
    % Subplot 1: vx
    subplot(3,1,1); hold on; grid on;
    plot(t, RefPlot.vx, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\dot{x}^d$');
    for i = 1:Num
        plot(t, M{i}.vx, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
        
        % 新增：标记最后一组失败的数据
        if i == Num
            valid_idx = find(~isnan(M{Num}.vx), 1, 'last'); % 找到最后一个有效数据点的索引
            if ~isempty(valid_idx)
                text(t(valid_idx), M{Num}.vx(valid_idx), ...
                    '$\times$ (Failed)', ...
                    'Color', M{Num}.color, ...
                    'FontSize', PlotCfg.fs * 0.8, ...
                    'Interpreter', 'latex', ...
                    'HorizontalAlignment', 'left', ...
                    'VerticalAlignment', 'bottom');
            end
        end
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$\dot{x}$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 2: vy
    subplot(3,1,2); hold on; grid on;
    plot(t, RefPlot.vy, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\dot{y}^d$');
    for i = 1:Num
        plot(t, M{i}.vy, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
        
        % 新增：标记最后一组失败的数据
        if i == Num
            valid_idx = find(~isnan(M{Num}.vy), 1, 'last');
            if ~isempty(valid_idx)
                text(t(valid_idx), M{Num}.vy(valid_idx), ...
                    '$\times$ (Failed)', ...
                    'Color', M{Num}.color, ...
                    'FontSize', PlotCfg.fs * 0.8, ...
                    'Interpreter', 'latex', ...
                    'HorizontalAlignment', 'left', ...
                    'VerticalAlignment', 'bottom');
            end
        end
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('$\dot{y}$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');

    % Subplot 3: vz
    subplot(3,1,3); hold on; grid on;
    plot(t, RefPlot.vz, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\dot{z}^d$');
    for i = 1:Num
        plot(t, M{i}.vz, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
        
        % 新增：标记最后一组失败的数据
        if i == Num
            valid_idx = find(~isnan(M{Num}.vz), 1, 'last');
            if ~isempty(valid_idx)
                text(t(valid_idx), M{Num}.vz(valid_idx), ...
                    '$\times$ (Failed)', ...
                    'Color', M{Num}.color, ...
                    'FontSize', PlotCfg.fs * 0.8, ...
                    'Interpreter', 'latex', ...
                    'HorizontalAlignment', 'left', ...
                    'VerticalAlignment', 'bottom');
            end
        end
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    xlabel('Time [s]', 'Interpreter','latex');
    ylabel('$\dot{z}$ [m/s]', 'Interpreter','latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    apply_format(PlotCfg);
end

function plot_compare_oritation(t, RefPlot, M, PlotCfg)
    figure('Name', 'Orientation Tracking Under Impacts', 'Position', [950, 100, 800, 1000]);
    Num = length(M);
    
    subplot(3,1,1); hold on; grid on;
    plot(t, RefPlot.roll, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\phi^d$');
    for i = 1:Num
        plot(t, M{i}.roll, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
        
        % 新增：标记最后一组失败的数据
        if i == Num
            valid_idx = find(~isnan(M{Num}.roll), 1, 'last');
            if ~isempty(valid_idx)
                text(t(valid_idx), M{Num}.roll(valid_idx), ...
                    '$\times$ (Failed)', ...
                    'Color', M{Num}.color, ...
                    'FontSize', PlotCfg.fs * 0.8, ...
                    'Interpreter', 'latex', ...
                    'HorizontalAlignment', 'left', ...
                    'VerticalAlignment', 'bottom');
            end
        end
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('Roll $\phi$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    subplot(3,1,2); hold on; grid on;
    plot(t, RefPlot.pitch, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\theta^d$');
    for i = 1:Num
        plot(t, M{i}.pitch, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
        
        % 新增：标记最后一组失败的数据
        if i == Num
            valid_idx = find(~isnan(M{Num}.pitch), 1, 'last');
            if ~isempty(valid_idx)
                text(t(valid_idx), M{Num}.pitch(valid_idx), ...
                    '$\times$ (Failed)', ...
                    'Color', M{Num}.color, ...
                    'FontSize', PlotCfg.fs * 0.8, ...
                    'Interpreter', 'latex', ...
                    'HorizontalAlignment', 'left', ...
                    'VerticalAlignment', 'bottom');
            end
        end
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    ylabel('Pitch $\theta$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');

    subplot(3,1,3); hold on; grid on;
    plot(t, RefPlot.yaw, '--', 'Color', PlotCfg.c_ref, 'LineWidth', PlotCfg.lw_ref, 'DisplayName', '$\psi^d$');
    for i = 1:Num
        plot(t, M{i}.yaw, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
        
        % 新增：标记最后一组失败的数据
        if i == Num
            valid_idx = find(~isnan(M{Num}.yaw), 1, 'last');
            if ~isempty(valid_idx)
                text(t(valid_idx), M{Num}.yaw(valid_idx), ...
                    '$\times$ (Failed)', ...
                    'Color', M{Num}.color, ...
                    'FontSize', PlotCfg.fs * 0.8, ...
                    'Interpreter', 'latex', ...
                    'HorizontalAlignment', 'left', ...
                    'VerticalAlignment', 'bottom');
            end
        end
    end
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    xlabel('Time [s]', 'Interpreter','latex');
    ylabel('Yaw $\psi$ [rad]', 'Interpreter', 'latex');
    legend('Interpreter','latex','Location','eastoutside');
    
    apply_format(PlotCfg);
end

function plot_compare_normalized_error(t, RefPlot, M, PlotCfg)
    figure('Name', 'Normalized State Tracking Error', 'Position', [500, 400, 900, 400]); hold on; grid on;
    Num = length(M);
    
    max_v_dev = 1.0;  % 线速度归一化基准 (m/s)
    max_a_dev = 0.5;  % 欧拉角归一化基准 (rad)
    w_v = 1.0 / max_v_dev; 
    w_a = 1.0 / max_a_dev;
    
    weights = [w_v, w_v, w_v, w_a, w_a, w_a];
    
    % 从第一组画到最后一组
    for i = 1:Num
        % 严谨计算绝对跟踪误差（测量状态 - 参考状态）
        err_matrix = [
            M{i}.vx - RefPlot.vx, ...
            M{i}.vy - RefPlot.vy, ...
            M{i}.vz - RefPlot.vz, ...
            M{i}.roll - RefPlot.roll, ...
            M{i}.pitch - RefPlot.pitch, ...
            M{i}.yaw - RefPlot.yaw
        ];
        
        weighted_err = err_matrix .* weights;
        norm_error = sqrt(sum(weighted_err.^2, 2)); % 求 L2 范数
        
        plot(t, norm_error, '-', 'Color', M{i}.color, 'LineWidth', M{i}.lw, 'DisplayName', M{i}.name);
        
        % 新增：标记最后一组失败的数据
        if i == Num
            valid_idx = find(~isnan(norm_error), 1, 'last');
            if ~isempty(valid_idx)
                text(t(valid_idx), norm_error(valid_idx), ...
                    '$\times$ (Failed)', ...
                    'Color', M{Num}.color, ...
                    'FontSize', PlotCfg.fs * 0.8, ...
                    'Interpreter', 'latex', ...
                    'HorizontalAlignment', 'left', ...
                    'VerticalAlignment', 'bottom');
            end
        end
    end
    
    xlim([PlotCfg.t_win(1) PlotCfg.t_win(2)]);
    
    xlabel('Time [s]', 'Interpreter', 'latex');
    ylabel('Normalized Error $||e||_W$', 'Interpreter', 'latex');
    legend('Interpreter', 'latex', 'Location', 'best'); % 自动寻找最空旷区域放置图例
    
    apply_format(PlotCfg);
end

% ---------------- 格式化与数据提取辅助函数 ----------------
function apply_format(PlotCfg)
    ax_list = findobj(gcf, 'Type', 'axes');
    for i = 1:length(ax_list)
        set(ax_list(i), 'FontSize', PlotCfg.fs, 'FontName', PlotCfg.fn, ...
            'Box', 'on', 'LineWidth', 1.0, 'XColor', 'k', 'YColor', 'k');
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
    Ref.vx = traj.velocity_d_x; Ref.vy = traj.velocity_d_y; Ref.vz = traj.velocity_d_z;
    q = [traj.orientation_d_w, traj.orientation_d_x, traj.orientation_d_y, traj.orientation_d_z];
    eul = quat2eul(q);
    Ref.roll = eul(:,3); Ref.pitch = eul(:,2); Ref.yaw = eul(:,1);
end

function S = load_method_state_grf_raw(folder, t0)
    state = readtable(fullfile(folder,'leg_controller_robot_state_topic.csv'));
    grf   = readtable(fullfile(folder,'leg_controller_grf_array.csv'));
    S.t = (state.timestamp - t0)/1e9;
    S.vx = state.velocity_x; S.vy = state.velocity_y; S.vz = state.velocity_z;
    q = [state.orientation_w, state.orientation_x, state.orientation_y, state.orientation_z];
    eul = quat2eul(q);
    S.roll = eul(:,3); S.pitch = eul(:,2); S.yaw = eul(:,1);
    
    S.grf_t = (grf.timestamp - t0)/1e9;
    S.grf0z = grf.grf_0_z; S.grf1z = grf.grf_1_z;
    S.grf2z = grf.grf_2_z; S.grf3z = grf.grf_3_z;
end

function idx0 = find_push_start_index(S, push_th)
    vnorm = sqrt(S.vx.^2 + S.vy.^2 + S.vz.^2);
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