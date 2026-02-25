function A = align_to_timebase(S, Ref, t_base)
% 把参考轨迹、GRF 插值到 t_base 上，并把"实测 + 参考"打包成一个结构体

A.t = t_base;

% measured
A.px = S.px; A.py = S.py; A.pz = S.pz;
A.roll = S.roll; A.pitch = S.pitch; A.yaw = S.yaw;
A.vx = S.vx; A.vy = S.vy; A.vz = S.vz;
A.wx = S.wx; A.wy = S.wy; A.wz = S.wz;

% reference interpolated
A.px_d = interp1(Ref.t, Ref.px, t_base, 'linear', NaN);
A.py_d = interp1(Ref.t, Ref.py, t_base, 'linear', NaN);
A.pz_d = interp1(Ref.t, Ref.pz, t_base, 'linear', NaN);

A.roll_d  = interp1(Ref.t, Ref.roll,  t_base, 'linear', NaN);
A.pitch_d = interp1(Ref.t, Ref.pitch, t_base, 'linear', NaN);
A.yaw_d   = interp1(Ref.t, Ref.yaw,   t_base, 'linear', NaN);

A.vx_d = interp1(Ref.t, Ref.vx, t_base, 'linear', NaN);
A.vy_d = interp1(Ref.t, Ref.vy, t_base, 'linear', NaN);
A.vz_d = interp1(Ref.t, Ref.vz, t_base, 'linear', NaN);

A.wx_d = interp1(Ref.t, Ref.wx, t_base, 'linear', NaN);
A.wy_d = interp1(Ref.t, Ref.wy, t_base, 'linear', NaN);
A.wz_d = interp1(Ref.t, Ref.wz, t_base, 'linear', NaN);

% GRF interpolated to base
A.grf0z = interp1(S.grf_t, S.grf0z, t_base, 'linear', NaN);
A.grf1z = interp1(S.grf_t, S.grf1z, t_base, 'linear', NaN);
A.grf2z = interp1(S.grf_t, S.grf2z, t_base, 'linear', NaN);
A.grf3z = interp1(S.grf_t, S.grf3z, t_base, 'linear', NaN);
end