clear; clc; close all;

%% 第一问：运动学自行车模型（开环测试）
% 车辆参数
lf = 2.168;          % 质心到前轴距离 [m]
lr = 1.907;          % 质心到后轴距离 [m]
L = lf + lr;         % 轴距 [m]
sigma = 2 * pi / 180;% 恒定前轮转角 [rad]
dt = 0.01;           % 仿真步长 [s]
v = 10;              % 恒定纵向车速 [m/s]

% 初始状态（后轴中心坐标及航向角）
X_kin = 1;
Y_kin = 10;
phi_kin = 0;

% 存储轨迹（后轴中心）
X_kin_traj = [];
Y_kin_traj = [];

for i = 1:7500
    % 记录后轴中心位置
    X_kin_traj = [X_kin_traj, X_kin];
    Y_kin_traj = [Y_kin_traj, Y_kin];

    % 运动学模型更新
    phi_dot = v / L * tan(sigma);
    phi_kin = phi_kin + phi_dot * dt;
    X_kin = X_kin + v * cos(phi_kin) * dt;
    Y_kin = Y_kin + v * sin(phi_kin) * dt;
end

%% 拓展问题：动力学自行车模型（选做）
% 动力学模型参数
Iz = 5633.44;        % 横摆转动惯量 [kg*m^2]
Cf = 100000;         % 前轮侧偏刚度 [N/rad]
Cr = 100000;         % 后轮侧偏刚度 [N/rad]
m = 1500;            % 车辆质量 [kg]

% 重置初始状态（后轴中心坐标，纵向速度恒定）
X_dyn = 1;
Y_dyn = 10;
phi_dyn = 0;
vx = v;              % 纵向速度 [m/s]（恒定）
vy = 0;              % 横向速度 [m/s]
omega = 0;           % 横摆角速度 [rad/s]

% 存储轨迹（后轴中心近似）
X_dyn_traj = [];
Y_dyn_traj = [];

for i = 1:5000
    X_dyn_traj = [X_dyn_traj, X_dyn];
    Y_dyn_traj = [Y_dyn_traj, Y_dyn];

    % 前后轮侧偏角（线性轮胎模型）
    alpha_f = sigma - (vy + lf * omega) / vx;
    alpha_r = - (vy - lr * omega) / vx;

    % 轮胎侧向力
    Fyf = -Cf * alpha_f;
    Fyr = -Cr * alpha_r;

    % 动力学方程
    a_y = (Fyf + Fyr) / m - vx * omega;  % 横向加速度
    alpha_dot = (lf * Fyf - lr * Fyr) / Iz; % 横摆角加速度

    % 积分
    vy = vy + a_y * dt;
    omega = omega + alpha_dot * dt;
    phi_dyn = phi_dyn + omega * dt;

    % 全局坐标更新（后轴中心运动，忽略质心偏移）
    X_dyn = X_dyn + (vx * cos(phi_dyn) - vy * sin(phi_dyn)) * dt;
    Y_dyn = Y_dyn + (vx * sin(phi_dyn) + vy * cos(phi_dyn)) * dt;
end

%% 绘制对比轨迹
% 运动学画图
figure;
plot(X_kin_traj, Y_kin_traj, 'b-', 'LineWidth', 1.5);
axis equal; grid on;
title('Kinematic Model (Normal)');

% 动力学画图
figure;
plot(X_dyn_traj, Y_dyn_traj, 'r--');
title('Dynamic Model (Diverged)');