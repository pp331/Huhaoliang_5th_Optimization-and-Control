%% 第二问：轨迹跟踪
clear; clc; close all

% 车辆参数
L = 2.168 + 1.907; % 轴距 L (原文lfr应为轴距L)
dt = 0.01;
v = 15; 
sim_steps = 2000;

% 纯跟踪参数
Ld = 15; % 前视距离 (Look-ahead distance)，可根据效果调整

% 参考轨迹 (正弦曲线)
X_ref = 0:0.1:200; 
Y_ref = 10 * sin(X_ref / 15); 

% 初始车辆状态 
X = X_ref(1); Y = Y_ref(1) + 3; phi = 0; 
X_vec = zeros(1, sim_steps); Y_vec = zeros(1, sim_steps);

% 预先计算参考点数量，方便查找
num_ref_points = length(X_ref);

for ii = 1:sim_steps
    X_vec(ii) = X; Y_vec(ii) = Y;
    
    % ===============================================================
    % ================= TODO 2.1: 实现纯跟踪算法 =====================
    
    % 步骤1: 在参考轨迹上找到距离车辆当前位置最近的点
    distances = sqrt((X_ref - X).^2 + (Y_ref - Y).^2);
    [~, current_index] = min(distances);
    
    % 步骤2: 从最近点开始向前搜索，找到第一个与车辆距离大于等于Ld的点作为目标点
    target_index = current_index;
    for j = current_index:num_ref_points
        dist_to_target = sqrt((X_ref(j) - X)^2 + (Y_ref(j) - Y)^2);
        if dist_to_target >= Ld
            target_index = j;
            break;
        end
    end
    
    % 获取目标点坐标
    Xt = X_ref(target_index);
    Yt = Y_ref(target_index);
    
    % 步骤3: 计算车辆到目标点的alpha角（车身朝向与目标点连线的夹角）
    alpha = atan2(Yt - Y, Xt - X) - phi;
    % 将alpha角归一化到 [-pi, pi] 范围内
    alpha = wrapToPi(alpha);
    
    % 步骤4: 根据纯跟踪公式计算前轮转向角 sigma
    % delta = arctan(2*L*sin(alpha) / Ld)
    sigma = atan2(2*L*sin(alpha), Ld);
    
    % ===============================================================

    % ================= TODO 2.2: 车辆状态更新 =================
    % 使用自行车运动学模型更新状态
    % x_dot = v * cos(phi)
    % y_dot = v * sin(phi)
    % phi_dot = (v / L) * tan(sigma)
    
    X = X + v * cos(phi) * dt;
    Y = Y + v * sin(phi) * dt;
    phi = phi + (v / L) * tan(sigma) * dt;
    % 将航向角phi归一化到 [-pi, pi] 范围内
    phi = wrapToPi(phi);
    % ===============================================================
    
    % 到达终点提前结束
    if X >= X_ref(end), break; end
end

% 绘图对比
figure; hold on; grid on;
plot(X_ref, Y_ref, 'k--', 'LineWidth', 2);
plot(X_vec(1:ii), Y_vec(1:ii), 'r-', 'LineWidth', 2);
legend('参考规划轨迹', '实际行驶轨迹');
title(['Pure Pursuit 跟踪 (Ld = ', num2str(Ld), 'm)']);
xlabel('X [m]'); ylabel('Y [m]'); axis equal;