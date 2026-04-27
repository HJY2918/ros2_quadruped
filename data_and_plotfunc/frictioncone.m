% 清理环境
clear; clc; close all;

% 参数设置
mu = 0.5;  % 摩擦系数
h = 10;    % 法向力 Fz 的最大值 (高度)

figure('Color', 'w', 'Name', 'Friction Cone Approximations');
hold on; grid on; view(45, 20);

% 1. 绘制真实的圆锥形摩擦锥 (True Friction Cone)
theta = linspace(0, 2*pi, 100);
z = linspace(0, h, 50);
[Theta, Z] = meshgrid(theta, z);
X_cone = mu * Z .* cos(Theta);
Y_cone = mu * Z .* sin(Theta);

% 半透明红色表示真实锥体
surf(X_cone, Y_cone, Z, 'FaceColor', 'r', 'EdgeColor', 'none', 'FaceAlpha', 0.6);

% 2. 绘制内逼近金字塔 (Inner Approximation - Conservative)
% 顶点在圆上: theta = pi/4, 3pi/4, 5pi/4, 7pi/4
theta_in = [pi/4, 3*pi/4, 5*pi/4, 7*pi/4, pi/4];
[Theta_in, Z_in] = meshgrid(theta_in, z);
X_in = mu * Z_in .* cos(Theta_in);
Y_in = mu * Z_in .* sin(Theta_in);

% 半透明绿色表示内逼近 (MPC常用的安全约束)
surf(X_in, Y_in, Z_in, 'FaceColor', 'g', 'EdgeColor', 'k', 'FaceAlpha', 0.6, 'LineWidth', 1.5);

% 3. 绘制外逼近金字塔 (Outer Approximation - Non-conservative)
% 边界为 |Fx| = mu*Fz, |Fy| = mu*Fz
X_out_base = mu * h * [1, -1, -1, 1, 1];
Y_out_base = mu * h * [1, 1, -1, -1, 1];
for i = 1:4
    patch([0, X_out_base(i), X_out_base(i+1)], ...
          [0, Y_out_base(i), Y_out_base(i+1)], ...
          [0, h, h], 'b', 'FaceAlpha', 0.1, 'EdgeColor', 'b', 'LineWidth', 1);
end

% 坐标轴与图例设置
xlabel('F_x (Tangential)', 'FontSize', 12, 'FontWeight', 'bold'); 
ylabel('F_y (Tangential)', 'FontSize', 12, 'FontWeight', 'bold'); 
zlabel('F_z (Normal)', 'FontSize', 12, 'FontWeight', 'bold');
title('Friction Cone vs. Pyramid Approximations', 'FontSize', 14);
legend('True Friction Cone', 'Inner Pyramid (Conservative & Safe)', ...
       'Outer Pyramid (Non-conservative)', 'Location', 'best');
axis equal;