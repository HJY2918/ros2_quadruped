clear all; clc; close all;

addpath('./utils')

%% Physics parameter
parameter.physics.gravitational_constant=9.81; % Gravity

% parameter.physics.sim2real_scale_factor=(13.3-11.6620+5.75)/5.75; % Real spirit 从仿真到实际物理系统的比例子
% parameter.physics.sim2real_scale_factor=1; % Sim spirit or A1
parameter.physics.sim2real_scale_factor=1.077; % Sim spirit or Go2 实际重量16.254kg, 仿真urdf模型重量为15.097kg

% parameter.physics.mass_body_body=parameter.physics.sim2real_scale_factor*5.75; % Only body weight of spirit
% parameter.physics.mass_body_body=parameter.physics.sim2real_scale_factor*6.0; % Only body weight of A1
parameter.physics.mass_body_body=parameter.physics.sim2real_scale_factor*6.921; % Only body weight of Go2 trunk质量为6.921, 见urdf

% parameter.physics.mass_body_leg=1.478; % Each leg weight of spirit
% parameter.physics.mass_body_leg=1.935; % Each leg weight of A1
parameter.physics.mass_body_leg=2.044; % Each leg weight of Go2

parameter.physics.mass_body=parameter.physics.mass_body_body+...
    4*parameter.physics.mass_body_leg; % Total body weight

% parameter.physics.hip_offset=[0.2263; 0.098; 0]; % Absolute hip offset from body COM of spirit
% parameter.physics.hip_offset=[0.1805; 0.047; 0]; % Absolute hip offset from body COM of A1
parameter.physics.hip_offset=[0.1934; 0.0465; 0]; % Absolute hip offset from body COM of Go2， 见urdf的leg_offset_x，leg_offset_y
% parameter.physics.hip_offset=[0.1934; 0.1465; 0];

% parameter.physics.inertia_body=parameter.physics.sim2real_scale_factor*...
%     diag([0.05; 0.1; 0.1]); % Body inertia of spirit
% parameter.physics.inertia_body=parameter.physics.sim2real_scale_factor*...
%     [0.0158533, -3.66e-5, -6.11e-5;
%     -3.66e-5, 0.0377999, -2.75e-5;
%     -6.11e-5, -2.75e-5, 0.0456542]; % Body inertia of A1
parameter.physics.inertia_body=parameter.physics.sim2real_scale_factor*...
    [0.02448, 1.2166e-4, 1.4849e-3;
    1.2166e-4, 0.098077, -3.12e-5;
    1.4849e-3, -3.12e-5, 0.107]; % Body inertia of Go2 body惯性矩阵

parameter.physics.inertia_body=parameter.physics.inertia_body+...
    4*parameter.physics.mass_body_leg*...
    diag([parameter.physics.hip_offset(2)^2+parameter.physics.hip_offset(3)^2;
    parameter.physics.hip_offset(1)^2+parameter.physics.hip_offset(3)^2; % 假定腿部重量集中在髋部
    parameter.physics.hip_offset(1)^2+parameter.physics.hip_offset(2)^2]); % Robot inertia (assume leg mass concentrated at hip)

parameter.name = "Go2"; % Model name
parameter.n = 12; % State dimension
parameter.m = 12; % Input dimension

%% Generate Dynamics Model
dynamicsModel(parameter);
