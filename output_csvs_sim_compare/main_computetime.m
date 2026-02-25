%% ===================== 机器人 CPU 计算耗时直方图分析 =====================
clear; clc;

% ---------------- Plot Configuration ----------------
PlotCfg.fs = 40;       % 建议 subplot 时字号设为 24-28
PlotCfg.lw = 4;        
PlotCfg.fn = 'Times';

% ---------------- Path & Folder Config ----------------
folders = { './manifoldmpc_sim/', './rfmpc_sim/'};
names   = { 'Ours', 'RF-MPC'};
Num = numel(folders);

% ---------------- Window & Threshold Config ----------------
v_th = 0.02;           % 运动检测阈值
K    = 1;              % 连续 K 个点超过阈值
t_win = [3, 12];       % 截取相对时间 3s - 12s
use_window = true;     

% ---------------- Load and Preprocess ----------------
M = cell(1, Num);
for i = 1:Num
    % 1. 分别加载每个文件夹的参考轨迹，计算该文件特有的 t0_ref 对齐基准
    ref_table = readtable(fullfile(folders{i}, 'local_planner_reference_state.csv'));
    v_norm = sqrt(ref_table.velocity_d_x.^2 + ref_table.velocity_d_y.^2 + ref_table.velocity_d_z.^2);
    
    % 查找该文件运动开始的索引 (保持你原有的逻辑)
    idx0 = find(filter(ones(1,K), 1, v_norm > v_th) == K, 1);
    
    % 获取该文件特有的起始时间戳 (Wall Time)
    % 假设采样是 500Hz，500个点代表 1s 的偏移量
    dt_sample = (ref_table.timestamp(2) - ref_table.timestamp(1)); 
    t0_ref = ref_table.timestamp(idx0) - 0 * dt_sample; 

    % 2. 加载计算耗时数据 (RobotPlan 消息)
    plan_table = readtable(fullfile(folders{i}, 'local_planner_robot_plan.csv'));
    
    % 对齐相对时间轴 (plan_t_rel = 0 对应你波形图中的 0s)
    plan_t_rel = (plan_table.timestamp - t0_ref) / 1e9;
    
    % 3. 截取 3s - 12s 窗口内的 CPU 耗时数据 (单位：ms)
    if use_window
        idx_win = (plan_t_rel >= t_win(1)) & (plan_t_rel <= t_win(2));
        M{i}.stat_data = plan_table.compute_time(idx_win); 
    else
        M{i}.stat_data = plan_table.compute_time(plan_t_rel >= 0);
    end
    
    % 4. 计算审稿人要求的统计指标
    M{i}.mean_val  = mean(M{i}.stat_data);
    M{i}.std_val   = std(M{i}.stat_data);
    M{i}.worst_val = max(M{i}.stat_data);
end

% ---------------- Plotting CPU-Time Histogram ----------------
figure('Color', 'w', 'Position', [100, 100, 900, 700]);
colors = {'#D95319', '#EDB120'}; % 橙色 (Ours), 黄色 (RF-MPC)

for i = 1:Num
    ax(i) = subplot(Num, 1, i);
    
    % 绘制耗时直方图 (横轴是 ms)
    % BinWidth 设为 0.05ms 以显示分布细节
    histogram(M{i}.stat_data, 'BinWidth', 0.05, 'Normalization', 'count', ...
        'FaceColor', colors{i}, 'EdgeColor', 'w', 'FaceAlpha', 0.8);
    
    grid on; hold on;
    
    % 绘制 300Hz (3.33ms) 截止线
    line_limit = 3.333;
    xl = xline(line_limit, 'r--', 'LineWidth', 2.5);
    xl.Label = '3.33 ms (300Hz)';
    xl.FontSize = 34;             % 显式放大标签字号
    xl.FontName = PlotCfg.fn;     % 保持字体一致 (Times)
    xl.FontWeight = 'bold';       % 加粗使其更醒目
    xl.LabelVerticalAlignment = 'top';
    xl.LabelHorizontalAlignment = 'right';
    
    % 在图上标注审稿人要求的三个关键数值
    stats_str = {sprintf(' Mean: %.3f ms', M{i}.mean_val), ...
                 sprintf(' Std: %.3f ms', M{i}.std_val), ...
                 sprintf(' Worst-case: %.3f ms', M{i}.worst_val)};
             
    % 将标注放在背景为白色的文本框中
    text(0.98, 0.75, stats_str, 'Units', 'normalized', ...
         'HorizontalAlignment', 'right', 'FontSize', PlotCfg.fs-8, ...
         'BackgroundColor', 'w', 'EdgeColor', 'k', 'FontName', PlotCfg.fn);

    title(['Algorithm: ', names{i}], 'FontSize', PlotCfg.fs-2);
    ylabel('Counts');
    if i == Num, xlabel('Computation Time [ms]'); end
    
    % 坐标轴优化
    set(gca, 'FontSize', PlotCfg.fs-4, 'FontName', PlotCfg.fn);
end

% 统一所有子图的横轴量程，方便审稿人对比两组分布的"胖瘦"
linkaxes(ax, 'x');
% xlim([0, ceil(max(cellfun(@(x) x.worst_val, M))*1.2)]); 
% 找到两个算法中最大的 Worst-case 值
max_latency = max([M{1}.worst_val, M{2}.worst_val]);

% 设置 X 轴范围：从 0 开始，到最大延迟的 1.2 倍结束（为红色限值线和文字留空）
xlim([2.5, max(2.0, max_latency * 1.0)]);

% 调用格式化函数 (如果你的工作空间已有此函数)
fmtfig(PlotCfg.fs, PlotCfg.lw, PlotCfg.fn);





% %% ===================== 机器人控制频率与计算耗时分析 =====================
% clear; clc;
% 
% % ---------------- Plot Configuration ----------------
% PlotCfg.fs = 40;       % 字体大小
% PlotCfg.lw = 5;        % 直方图边框线宽
% PlotCfg.fn = 'Times';
% 
% % ---------------- Path & Folder Config ----------------
% folders = { './manifoldmpc_sim/', './rfmpc_sim/'};
% names   = { 'Ours', 'RF-MPC'};
% Num = numel(folders);
% 
% % ---------------- Window & Threshold Config ----------------
% v_th = 0.02;           % 运动检测阈值
% K    = 1;              % 连续K个点超过阈值才算开始
% dt_grid = 0.002;       % 500Hz 采样网格 (用于插值对齐)
% t_win = [3, 12];       % 统计窗口：对齐后的第 3s 到第 12s
% use_window = true;     % 是否截取窗口数据进行统计分析
% 
% % ---------------- Load and Preprocess ----------------
% M = cell(1, Num);
% t_end_each = nan(1, Num);
% 
% for i = 1:Num
%     % 1. 加载参考轨迹以确定起始时间 t0
%     ref_table = readtable(fullfile(folders{i}, 'local_planner_reference_state.csv'));
%     vx_ref = ref_table.velocity_d_x;
%     vy_ref = ref_table.velocity_d_y;
%     vz_ref = ref_table.velocity_d_z;
%     v_norm = sqrt(vx_ref.^2 + vy_ref.^2 + vz_ref.^2);
% 
%     % 查找运动开始的索引
%     idx0 = 1;
%     flag = v_norm > v_th;
%     for k = 1:(numel(flag)-K+1)
%         if all(flag(k:k+K-1))
%             idx0 = k; break;
%         end
%     end
%     t0_ref = ref_table.timestamp(idx0); % 以此时间戳作为逻辑 0 点
% 
%     % 2. 加载计算耗时数据 (RobotPlan 消息)
%     plan_table = readtable(fullfile(folders{i}, 'local_planner_robot_plan.csv'));
% 
%     % 转换时间轴：(当前时间戳 - 运动开始时间戳) / 1e9
%     plan_t_rel = (plan_table.timestamp - t0_ref) / 1e9;
%     comp_ms = plan_table.compute_time; % 毫秒
% 
%     if use_window
%         % 筛选出落在时间窗口内的索引
%         idx_win = (plan_t_rel >= t_win(1)) & (plan_t_rel <= t_win(2));
%         M{i}.t_plot = plan_t_rel(idx_win);
%         M{i}.comp_val = comp_ms(idx_win);
%         M{i}.freq_val = 1000 ./ comp_ms(idx_win); % 计算频率 (Hz)
%     else
%         M{i}.t_plot = plan_t_rel;
%         M{i}.comp_val = comp_ms;
%         M{i}.freq_val = 1000 ./ comp_ms;
%     end
% 
% end
% 
% 
% % ---------------- Plotting Histogram ----------------
% figure('Color', 'w', 'Position', [100, 100, 800, 600]);
% colors = {'#0072BD', '#D95319'}; % 蓝色和橙色
% % % --- Subplot 1: Compute Time (ms) ---
% % subplot(2, 1, 1);
% % hold on; grid on;
% % for i = 1:Num
% %     plot(M{i}.t_plot, M{i}.comp_val, 'LineWidth', PlotCfg.lw, 'Color', colors{i}, 'DisplayName', names{i});
% % end
% % % 3.33ms 限制线
% % yline(3.333, 'r--', '3.33ms (300Hz Limit)', 'LineWidth', 2, 'FontSize', PlotCfg.fs-6);
% % ylabel('Compute Time [ms]');
% % title('Computational Latency over Time');
% % legend('Location', 'northeast');
% % set(gca, 'FontSize', PlotCfg.fs-4, 'FontName', PlotCfg.fn);
% 
% % --- Subplot 2: Frequency (Hz) ---
% figure(1);
% hold on; grid on;
% for i = 1:Num
%     plot(M{i}.t_plot, M{i}.freq_val, 'LineWidth', PlotCfg.lw, 'Color', colors{i}, 'DisplayName', names{i});
% end
% % 300Hz 限制线
% yline(300, 'r--', '300Hz Target', 'LineWidth', PlotCfg.lw, 'FontSize', PlotCfg.fs-6,'DisplayName', '300Hz');
% ylabel('Frequency [Hz]');
% xlabel('Time [s]');
% title('MPC Compute Frequency over Time');
% legend('Location', 'northeast');
% 
% % 统一 X 轴
% linkaxes(findall(gcf, 'type', 'axes'), 'x');
% xlim(t_win); % 强制显示 3s - 12s
% fmtfig(PlotCfg.fs, PlotCfg.lw, PlotCfg.fn);
