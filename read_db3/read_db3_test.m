%% ===================== 简化后的直接读取脚本 =====================
clear; clc;

% 1. 加载 bag 文件 (指向包含 .db3 文件的文件夹)
bagPath = "/home/hjy/ros2_quadruped/data/rfmpc_sim";
bag = ros2bag(bagPath);

% 2. 筛选话题
bagPlan = select(bag, "Topic", "/local_planner/robot_plan");
bagRef  = select(bag, "Topic", "/local_planner/reference_state");

% 3. 读取消息
% readMessages 会自动根据你编译的消息定义进行反序列化
% 1. 加载 bag 索引（不加载实际数据，速度很快）
bag = ros2bag("/home/hjy/ros2_quadruped/data/rfmpc_sim");
% 2. 筛选特定话题
bag_plan = select(bag, "Topic", "/local_planner/robot_plan");

%% 3. 只读取前 10 条测试，看是否还卡死,
msgs_test = readMessages(bag_plan, 1:10); 
% msgs_test = readMessages(bag_plan);

% 1. 提取计算耗时 (将 cell 转换为 double 数组)
comp_data = cellfun(@(m) double(m.compute_time), msgs_test);

% 2. 计算统计指标
m_val = mean(comp_data);
s_val = std(comp_data);
w_val = max(comp_data);

% 3. 绘图
figure('Color', 'w');
hold on; grid on;

% 绘制直方图 (由于只有10条，BinWidth 可以稍微设大一点或者让系统自动)
histogram(comp_data, 'FaceColor', '#0072BD', 'EdgeColor', 'w');

% 标注 300Hz 的实时性限制线 (3.33ms)
xl = xline(3.333, 'r--', 'LineWidth', 2.5);
xl.Label = '3.33 ms Deadline';
xl.FontSize = 18;
xl.LabelVerticalAlignment = 'top';
xl.LabelHorizontalAlignment = 'right';

% 标注统计数值
stats_str = {sprintf('Mean: %.3f ms', m_val), ...
             sprintf('Std: %.3f ms', s_val), ...
             sprintf('Worst: %.3f ms', w_val)};
         
text(0.95, 0.8, stats_str, 'Units', 'normalized', ...
     'HorizontalAlignment', 'right', 'FontSize', 16, ...
     'BackgroundColor', 'w', 'EdgeColor', 'k', 'FontName', 'Times New Roman');

% 完善标签
xlabel('Computation Time [ms]', 'FontSize', 18, 'FontName', 'Times New Roman');
ylabel('Counts', 'FontSize', 18, 'FontName', 'Times New Roman');
title('CPU-Time Histogram (First 10 Samples)', 'FontSize', 20);

% 调整显示范围
xlim([0, max(4.0, w_val * 1.2)]);