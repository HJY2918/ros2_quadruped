function S = load_method(folder)
% 读取 robot state 和 grf，并生成相对时间轴（秒）

state = readtable(fullfile(folder,'leg_controller_robot_state_topic.csv'));
grf   = readtable(fullfile(folder,'leg_controller_grf_array.csv'));

t0 = state.timestamp(1);                 % ns
t  = (state.timestamp - t0)/1e9;         % s

% quat -> eul (MATLAB quat2eul expects [w x y z], returns [z y x] by default convention;
% 你原来用的索引顺序我保持不动)
q = [state.orientation_w, state.orientation_x, state.orientation_y, state.orientation_z];
eul = quat2eul(q);

S.t0_ns = t0;
S.t = t;

S.px = state.position_x;  S.py = state.position_y;  S.pz = state.position_z;
S.vx = state.velocity_x;  S.vy = state.velocity_y;  S.vz = state.velocity_z;
S.wx = state.omega_x;     S.wy = state.omega_y;     S.wz = state.omega_z;

S.roll  = eul(:,3);
S.pitch = eul(:,2);
S.yaw   = eul(:,1);

% GRF 原始时间（后面插值到 state 时间轴）
S.grf_t = (grf.timestamp - t0)/1e9;

S.grf0z = grf.grf_0_z; S.grf1z = grf.grf_1_z;
S.grf2z = grf.grf_2_z; S.grf3z = grf.grf_3_z;
end























