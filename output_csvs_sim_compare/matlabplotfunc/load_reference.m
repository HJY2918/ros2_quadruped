function Ref = load_reference(folder, t0_ns)
% 读取参考轨迹，并转到同一个 t0 下的相对时间轴

traj = readtable(fullfile(folder,'local_planner_reference_state.csv'));

Ref.t = (traj.timestamp - t0_ns)/1e9;

Ref.px = traj.position_d_x; Ref.py = traj.position_d_y; Ref.pz = traj.position_d_z;
Ref.vx = traj.velocity_d_x; Ref.vy = traj.velocity_d_y; Ref.vz = traj.velocity_d_z;
Ref.wx = traj.omega_d_x;    Ref.wy = traj.omega_d_y;    Ref.wz = traj.omega_d_z;

q = [traj.orientation_d_w, traj.orientation_d_x, traj.orientation_d_y, traj.orientation_d_z];
eul = quat2eul(q);
Ref.roll  = eul(:,3);
Ref.pitch = eul(:,2);
Ref.yaw   = eul(:,1);
end