% 参数设置
omega = 2*3.1415926*3.0;  % 截止频率（rad/s） 2 * PI * fc , fc = 3
xi = 0.7;         % 阻尼比
T = 0.002;        % 采样时间（秒）

% 计算连续时间传递函数
s = tf('s');
G_s = omega^2 / (s^2 + 2*xi*omega*s + omega^2);

% 离散化传递函数
G_z = c2d(G_s, T, 'tustin');

% 打印离散传递函数
disp(G_z);

% 计算离散状态空间模型
[Ad, Bd, Cd, Dd] = ssdata(G_z);
disp('Discrete state-space matrices:');
disp('A = '); disp(Ad);
disp('B = '); disp(Bd);
disp('C = '); disp(Cd);
disp('D = '); disp(Dd);
