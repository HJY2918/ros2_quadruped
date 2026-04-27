%% ===================== 机器人 CPU 计算耗时直方图分析 =====================
%% ===================== 机器人 CPU 计算耗时直方图分析 =====================
clear; clc;

% ---------------- Plot Configuration (统一视觉规范) ----------------
PlotCfg.fs = 35;                 % 建议字号，兼顾清晰度与排版
PlotCfg.lw = 4;        
PlotCfg.fn = 'Times New Roman';

% 黄金配色方案 (与时域轨迹图严格对应)
PlotCfg.c_ours  = [0.400, 0.400, 0.400];   % 
PlotCfg.c_base  = [0.000, 0.447, 0.741];   % RF-MPC: 科技蓝
PlotCfg.c_limit = [1.000, 0.000, 0.000];   

% ---------------- Path & Folder Config ----------------
folders = { './experiment_data/ours_time_0/', './experiment_data/rf_time_0/'};
names   = { 'Ours', 'RF-MPC'};
Num = numel(folders);

% ---------------- Window & Threshold Config ----------------
v_th = 0.02;           % 运动检测阈值
K    = 1;              % 连续 K 个点超过阈值
t_win = [0, 25];       % 截取相对时间 3s - 25s
use_window = true;     

% ---------------- Load and Preprocess ----------------
M = cell(1, Num);
for i = 1:Num
    % 1. 分别加载每个文件夹的参考轨迹，计算对齐基准
    ref_table = readtable(fullfile(folders{i}, 'local_planner_reference_state.csv'));
    v_norm = sqrt(ref_table.velocity_d_x.^2 + ref_table.velocity_d_y.^2 + ref_table.velocity_d_z.^2);
    
    idx0 = find(filter(ones(1,K), 1, v_norm > v_th) == K, 1);
    
    dt_sample = (ref_table.timestamp(2) - ref_table.timestamp(1)); 
    t0_ref = ref_table.timestamp(idx0) - 0 * dt_sample; 
    
    % 2. 加载计算耗时数据
    plan_table = readtable(fullfile(folders{i}, 'local_planner_robot_plan.csv'));
    plan_t_rel = (plan_table.timestamp - t0_ref) / 1e9;
    
    % 3. 截取时间窗口内的数据 (单位：ms)
    if use_window
        idx_win = (plan_t_rel >= t_win(1)) & (plan_t_rel <= t_win(2));
        M{i}.stat_data = plan_table.compute_time(idx_win); 
        M{i}.linear_data = plan_table.lineartime(idx_win);
        M{i}.qpbuild_data = plan_table.qpconstrution_time(idx_win);
        M{i}.qpsolve_data = plan_table.qpsolving_time(idx_win);
    else
        M{i}.stat_data = plan_table.compute_time(plan_t_rel >= 0);
        M{i}.linear_data = plan_table.lineartime(plan_t_rel >= 0);
        M{i}.qpbuild_data = plan_table.qpconstrution_time(plan_t_rel >= 0);
        M{i}.qpsolve_data = plan_table.qpsolving_time(plan_t_rel >= 0);
    end
    
    % 4. 计算统计指标
    M{i}.mean_val  = mean(M{i}.stat_data);
    M{i}.std_val   = std(M{i}.stat_data);
    M{i}.worst_val = max(M{i}.stat_data);
    
    % 计算拆分指标的均值
    M{i}.mean_linear  = mean(M{i}.linear_data);
    M{i}.mean_qpbuild = mean(M{i}.qpbuild_data);
    M{i}.mean_qpsolve = mean(M{i}.qpsolve_data);
    M{i}.mean_other   = max(0, M{i}.mean_val - (M{i}.mean_linear + M{i}.mean_qpbuild + M{i}.mean_qpsolve));
end

% ---------------- Plotting CPU-Time Histogram ----------------
figure('Color', 'w', 'Position', [100, 100, 950, 750]);

% 将统一颜色存入 cell 数组，方便循环调用
colors = {PlotCfg.c_ours, PlotCfg.c_base}; 

for i = 1:Num
    ax(i) = subplot(Num, 1, i);
    
    % 绘制耗时直方图
    % FaceAlpha 设为 0.85，让颜色饱满但不刺眼
    histogram(M{i}.stat_data, 'BinWidth', 0.05, 'Normalization', 'count', ...
        'FaceColor', colors{i}, 'EdgeColor', 'w', 'FaceAlpha', 0.85);
    
    grid on; hold on;
    
    % 绘制截止线 (深灰色粗虚线)
    if i == 1
        line_limit = 3.333;
        label_str = '3.33 ms (300Hz)';
    else
        line_limit = 4.0;
        label_str = '4.0 ms (250Hz)';
    end
    
    xl = xline(line_limit, '--', 'Color', PlotCfg.c_limit, 'LineWidth', 3.5);
    xl.Label = label_str;
    xl.FontSize = PlotCfg.fs - 4;             
    xl.FontName = PlotCfg.fn;     
    xl.FontWeight = 'bold';       
    xl.LabelVerticalAlignment = 'top';
    xl.LabelHorizontalAlignment = 'left'; % 改为 left，防止被挤出画布边缘
    
    % 标注统计数值
    stats_str = {sprintf(' Mean: %.3f ms', M{i}.mean_val), ...
                 sprintf(' Std: %.3f ms', M{i}.std_val), ...
                 sprintf(' Worst-case: %.3f ms', M{i}.worst_val)};
             
    % 将标注放在背景半透明的白框中，防止被柱状图遮挡
    text(0.98, 0.75, stats_str, 'Units', 'normalized', ...
         'HorizontalAlignment', 'right', 'FontSize', PlotCfg.fs-6, ...
         'BackgroundColor', [1 1 1 0.85], 'EdgeColor', [0.3 0.3 0.3], ...
         'LineWidth', 1.0, 'FontName', PlotCfg.fn);
     
    % 标题和坐标轴
    title(['Algorithm: ', names{i}], 'FontSize', PlotCfg.fs, 'FontWeight', 'bold');
    ylabel('Counts', 'FontSize', PlotCfg.fs);
    ylim([0 1000]);
    if i == Num
        xlabel('Computation Time [ms]', 'FontSize', PlotCfg.fs); 
    end
    
    % 坐标轴优化
    set(gca, 'FontSize', PlotCfg.fs-4, 'FontName', PlotCfg.fn, ...
             'Box', 'on', 'LineWidth', 1.2);
end

% 统一所有子图的横轴量程
linkaxes(ax, 'x');
max_latency = max([M{1}.worst_val, M{2}.worst_val]);

% 设置 X 轴范围：为了给右侧的文字和限值线留出缓冲空间
xlim([2.0, max(4.5, max_latency * 1.0)]);

% 如果你有 fmtfig 函数，这里可以保留，或者使用上面 set(gca) 已经完成的优化
fmtfig(PlotCfg.fs, PlotCfg.lw, PlotCfg.fn);


% =========================================================================
% ================ 新增：按审稿人要求绘制各个计算阶段的分解柱状图 ================
% =========================================================================
figure('Color', 'w', 'Position', [200, 200, 800, 700]);

% 准备绘图数据矩阵: Rows对应不同算法，Columns对应不同耗时阶段
% 列顺序：线性化时间, QP构建时间, QP求解时间, 其他时间(如状态更新等)
bar_data = zeros(Num, 4);
for i = 1:Num
    bar_data(i, 1) = M{i}.mean_linear;
    bar_data(i, 2) = M{i}.mean_qpbuild;
    bar_data(i, 3) = M{i}.mean_qpsolve;
    bar_data(i, 4) = M{i}.mean_other;
end

% 绘制堆积柱状图
b = bar(bar_data, 'stacked', 'FaceColor', 'flat', 'EdgeColor', 'k', 'LineWidth', 1.5);

% 自定义配色 (参考学术论文常用配色)
b(1).CData = [0.4660, 0.6740, 0.1880]; % 绿: Linearization
b(2).CData = [0.9290, 0.6940, 0.1250]; % 黄: QP Construction
b(3).CData = [0.8500, 0.3250, 0.0980]; % 红: QP Solving
b(4).CData = [0.6000, 0.6000, 0.6000]; % 灰: Other

% 图像格式调整
set(gca, 'XTickLabel', names, 'FontSize', PlotCfg.fs-8, 'FontName', PlotCfg.fn, 'LineWidth', 1.5);
ylabel('Computation Time [ms]', 'FontSize', PlotCfg.fs, 'FontName', PlotCfg.fn);
title('Breakdown of MPC Computation Time', 'FontSize', PlotCfg.fs-4, 'FontName', PlotCfg.fn);
legend({'Linearization', 'QP Construction', 'QP Solving', 'Other Overhead'}, ...
       'Location', 'northwest', 'FontSize', PlotCfg.fs-12, 'FontName', PlotCfg.fn);
grid on;

% 在柱状图上方标注总时间
for i = 1:Num
    total_t = sum(bar_data(i, :));
    text(i, total_t + 0.1, sprintf('Total:\n%.2f ms', total_t), ...
         'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
         'FontSize', PlotCfg.fs-10, 'FontWeight', 'bold', 'FontName', PlotCfg.fn);
end

ylim([0, max(sum(bar_data, 2)) * 1.3]); % 留出顶部文字空间

% ---------------- 在控制台输出方便写入论文的表格数据 ----------------
fprintf('\n================== Computation Time Breakdown Table (Mean values in ms) ==================\n');
fprintf('%-15s | %-15s | %-15s | %-15s | %-15s | %-15s\n', 'Algorithm', 'Total Time', 'Linearization', 'QP Build', 'QP Solve', 'Other');
fprintf(repmat('-', 1, 95)); fprintf('\n');
for i = 1:Num
    fprintf('%-15s | %-15.3f | %-15.3f | %-15.3f | %-15.3f | %-15.3f\n', ...
        names{i}, M{i}.mean_val, M{i}.mean_linear, M{i}.mean_qpbuild, M{i}.mean_qpsolve, M{i}.mean_other);
end
fprintf(repmat('-', 1, 95)); fprintf('\n==========================================================================================\n\n');
