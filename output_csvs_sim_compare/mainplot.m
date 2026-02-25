clear; clc;

% ---------------- Config ----------------
folders = { './manifoldmpc_sim/', './rfmpc_sim/', './nmpc_sim/' };
names   = { 'Ours', 'RF-MPC', 'NMPC' };

v_th = 0.02;     % 速度阈值（m/s），你可按数据改成 0.01~0.05
K    = 1;        % 连续K个点超过阈值才算开始（抗抖动）
dt_grid = 0.002; % 统一时间轴分辨率（秒），按你日志频率调整
t_max_cap = inf; % 想限制最大对比时长可设比如 20

t_win = [0, 7];  % 对齐后画局部窗口（从参考开始算起），想画全程就设 use_window=false
use_window = true;

% ---------------- Load, find ref-start, shift time ----------------
S = cell(1,3);      % 实际状态/GRF
Ref = cell(1,3);    % 参考

t_end_each = nan(1,3);

for i = 1:3
    Ref{i} = load_reference_raw(folders{i}); 
    idx0 = find_ref_start_index(Ref{i}, v_th, K); % 查找轨迹的开始时间
    t0_ref = Ref{i}.t(idx0-500);

    S{i} = load_method_state_grf_raw(folders{i}); % 加载 state/grf

    % 关键：以"参考开始时刻"作为 t=0
    % 假设 recorder 对齐：state/grf 的时间戳与 reference 同一时基（通常同 bag/同系统时钟）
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
M = cell(1,3);
for i = 1:3
    M{i}.name  = names{i};

    % measured
    M{i}.pz    = interp1(S{i}.t, S{i}.pz,    t_grid, 'linear', NaN);
    M{i}.pitch = interp1(S{i}.t, S{i}.pitch, t_grid, 'linear', NaN);
    M{i}.vx    = interp1(S{i}.t, S{i}.vx,    t_grid, 'linear', NaN);
    M{i}.wz    = interp1(S{i}.t, S{i}.wz,    t_grid, 'linear', NaN);

    % GRF: 先插到 t_grid（用grf自己的时间轴）
    M{i}.grf0z = interp1(S{i}.grf_t, S{i}.grf0z, t_grid, 'linear', NaN);
    M{i}.grf1z = interp1(S{i}.grf_t, S{i}.grf1z, t_grid, 'linear', NaN);
    M{i}.grf2z = interp1(S{i}.grf_t, S{i}.grf2z, t_grid, 'linear', NaN);
    M{i}.grf3z = interp1(S{i}.grf_t, S{i}.grf3z, t_grid, 'linear', NaN);

    % reference (each folder's ref shifted; but content should match)
    M{i}.pz_d    = interp1(Ref{i}.t, Ref{i}.pz,    t_grid, 'linear', NaN);
    M{i}.pitch_d = interp1(Ref{i}.t, Ref{i}.pitch, t_grid, 'linear', NaN);
    M{i}.vx_d    = interp1(Ref{i}.t, Ref{i}.vx,    t_grid, 'linear', NaN);
    M{i}.wz_d    = interp1(Ref{i}.t, Ref{i}.wz,    t_grid, 'linear', NaN);
end

% 参考曲线只需要一条：用 Ours 的 reference（已经对齐到 t=0）
RefPlot.pz    = M{1}.pz_d;
RefPlot.pitch = M{1}.pitch_d;
RefPlot.vx    = M{1}.vx_d;
RefPlot.wz    = M{1}.wz_d;

% ---------------- Window slice ----------------
if use_window
    idx = (t_grid >= t_win(1)) & (t_grid <= t_win(2));
    t_plot = t_grid(idx);
    RefPlot = slice_refplot(RefPlot, idx);
    for i=1:3
        M{i} = slice_struct_by_index(M{i}, idx);
    end
else
    t_plot = t_grid;
end

% ---------------- Plots ----------------
plot_compare_pose(t_plot, RefPlot, M);
plot_compare_twist(t_plot, RefPlot, M);
plot_compare_grf(t_plot, M);

% ===================== Functions =====================

function Ref = load_reference_raw(folder)
traj = readtable(fullfile(folder,'local_planner_reference_state.csv'));
t0 = traj.timestamp(1);
Ref.t = (traj.timestamp - t0)/1e9;

Ref.pz = traj.position_d_z;
Ref.vx = traj.velocity_d_x; Ref.vy = traj.velocity_d_y; Ref.vz = traj.velocity_d_z;
Ref.wz = traj.omega_d_z;

q = [traj.orientation_d_w, traj.orientation_d_x, traj.orientation_d_y, traj.orientation_d_z];
eul = quat2eul(q);
Ref.pitch = eul(:,2);
end


function S = load_method_state_grf_raw(folder)
state = readtable(fullfile(folder,'leg_controller_robot_state_topic.csv'));
grf   = readtable(fullfile(folder,'leg_controller_grf_array.csv'));

t0 = state.timestamp(1);
S.t = (state.timestamp - t0)/1e9;

S.pz = state.position_z;
S.vx = state.velocity_x; S.vy = state.velocity_y; S.vz = state.velocity_z;
S.wz = state.omega_z;

q = [state.orientation_w, state.orientation_x, state.orientation_y, state.orientation_z];
eul = quat2eul(q);
S.pitch = eul(:,2);

S.grf_t = (grf.timestamp - t0)/1e9;
S.grf0z = grf.grf_0_z; S.grf1z = grf.grf_1_z;
S.grf2z = grf.grf_2_z; S.grf3z = grf.grf_3_z;
end


function idx0 = find_ref_start_index(Ref, v_th, K)
vnorm = sqrt(Ref.vx.^2 + Ref.vy.^2 + Ref.vz.^2);

flag = vnorm > v_th;
% 找到第一个"连续K个为真"的位置
idx0 = NaN;
for i = 1:(numel(flag)-K+1)
    if all(flag(i:i+K-1))
        idx0 = i;
        break;
    end
end

if isnan(idx0)
    % 兜底：如果一直没超过阈值，就取第一个样本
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


% ---------------- Plot helpers ----------------
function plot_compare_pose(t, RefPlot, M)
figure;

subplot(2,1,1);
plot(t, RefPlot.pz, 'k--', 'DisplayName', '$p_z^d$'); hold on;
for i=1:3, plot(t, M{i}.pz, 'DisplayName', M{i}.name); end
hold off; grid on;
xlabel('Time from ref start [s]'); ylabel('Height [m]');
legend('Interpreter','latex','Location','eastoutside');

subplot(2,1,2);
plot(t, RefPlot.pitch, 'k--', 'DisplayName', '$\theta^d$'); hold on;
for i=1:3, plot(t, M{i}.pitch, 'DisplayName', M{i}.name); end
hold off; grid on;
xlabel('Time [s]'); ylabel('Pitch [rad]');
legend('Interpreter','latex','Location','eastoutside');

fmtfig(22,1,'Times');
end


function plot_compare_twist(t, RefPlot, M)
figure;

subplot(2,1,1);
plot(t, RefPlot.vx, 'k--', 'DisplayName', '$v_x^d$'); hold on;
for i=1:3, plot(t, M{i}.vx, 'DisplayName', M{i}.name); end
hold off; grid on;
xlabel('Time [s]'); ylabel('Velocity [m/s]');
legend('Interpreter','latex','Location','eastoutside');

subplot(2,1,2);
plot(t, RefPlot.wz, 'k--', 'DisplayName', '$\omega_z^d$'); hold on;
for i=1:3, plot(t, M{i}.wz, 'DisplayName', M{i}.name); end
hold off; grid on;
xlabel('Time [s]'); ylabel('Yaw rate [rad/s]');
legend('Interpreter','latex','Location','eastoutside');

fmtfig(22,1,'Times');
end


function plot_compare_grf(t, M)
figure;

subplot(2,1,1);
plot(t, M{1}.grf0z, 'DisplayName', [M{1}.name ' FL']); hold on;
plot(t, M{1}.grf1z, 'DisplayName', [M{1}.name ' FR']);
plot(t, M{2}.grf0z, 'DisplayName', [M{2}.name ' FL']);
plot(t, M{2}.grf1z, 'DisplayName', [M{2}.name ' FR']);
plot(t, M{3}.grf0z, 'DisplayName', [M{3}.name ' FL']);
plot(t, M{3}.grf1z, 'DisplayName', [M{3}.name ' FR']);
hold off; grid on;
xlabel('Time [s]'); ylabel('Front GRF [N]');
legend('Location','eastoutside');

subplot(2,1,2);
plot(t, M{1}.grf2z, 'DisplayName', [M{1}.name ' RL']); hold on;
plot(t, M{1}.grf3z, 'DisplayName', [M{1}.name ' RR']);
plot(t, M{2}.grf2z, 'DisplayName', [M{2}.name ' RL']);
plot(t, M{2}.grf3z, 'DisplayName', [M{2}.name ' RR']);
plot(t, M{3}.grf2z, 'DisplayName', [M{3}.name ' RL']);
plot(t, M{3}.grf3z, 'DisplayName', [M{3}.name ' RR']);
hold off; grid on;
xlabel('Time [s]'); ylabel('Rear GRF [N]');
legend('Location','eastoutside');

fmtfig(18,1,'Times');
end
