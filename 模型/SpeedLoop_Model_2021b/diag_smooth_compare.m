%% ========================================================================
%  diag_smooth_compare.m
%  目的：对比"开环 I/f 强拖 -> 闭环"衔接优化前后的转速与电流给定波形
%  改前：加速度 50、积分初值 0.54964（0.02N·m 工况遗留）、2s 时已达 115rpm
%  改后：加速度 25.87、积分初值 0.2831（按当前 0.01N·m 工况实测稳态值）
%  说明：两个模型都在此脚本内独立加载运行，不依赖外部工作区变量
% ========================================================================
clear L Pn Rs Ke Udc spd_kp spd_ki curr %#ok<CLVAR>  % 清掉可能与数据字典冲突的变量
warning('off','all');

mdlDir  = 'D:\100W\PMSM\文件夹2：代码模型\17_Speedloop_ABZ\17_Speedloop_ABZ\SpeedLoop_Model_2021b';
oldFile = 'speedloop_before_smooth_20261202_2314';   % 改前备份（模型名 = 文件名）
newFile = 'speedloop';                                % 当前已优化模型
cd(mdlDir);

%% 1) 跑改前版本
bdclose('all');
load_system(oldFile);
outOld = sim(oldFile, 'StopTime', '3.2');
tOld   = double(outOld.logsout{4}.Values.Time);
rpmOld = double(squeeze(outOld.logsout{4}.Values.Data)); rpmOld = rpmOld(:);
tOldI  = double(outOld.logsout{2}.Values.Time);
iqOld  = double(squeeze(outOld.logsout{2}.Values.Data)); iqOld = iqOld(:);
bdclose('all');

%% 2) 跑改后版本
load_system(newFile);
outNew = sim(newFile, 'StopTime', '3.2');
tNew   = double(outNew.logsout{4}.Values.Time);
rpmNew = double(squeeze(outNew.logsout{4}.Values.Data)); rpmNew = rpmNew(:);
tNewI  = double(outNew.logsout{2}.Values.Time);
iqNew  = double(squeeze(outNew.logsout{2}.Values.Data)); iqNew = iqNew(:);

%% 3) 打印关键指标
pkOld = max(rpmOld(tOld >= 2.0));
pkNew = max(rpmNew(tNew >= 2.0));
fprintf('\n%-10s %12s %12s\n', '指标', '改前', '改后');
fprintf('%-10s %12.2f %12.2f\n', '2.0s 转速', rpmOld(find(tOld <= 2.0, 1, 'last')), rpmNew(find(tNew <= 2.0, 1, 'last')));
fprintf('%-10s %12.2f %12.2f\n', '切换后峰值', pkOld, pkNew);
fprintf('%-10s %11.1f%% %11.1f%%\n', '超调量', (pkOld - 60)/60*100, (pkNew - 60)/60*100);
fprintf('%-10s %12.2f %12.2f\n', '3.1s 转速', rpmOld(find(tOld <= 3.1, 1, 'last')), rpmNew(find(tNew <= 3.1, 1, 'last')));

%% 4) 画图
fig = figure('Color', 'w', 'Position', [100 100 980 700]);

subplot(2,1,1);
plot(tOld, rpmOld, 'Color', [0.85 0.33 0.10], 'LineWidth', 1.0); hold on;
plot(tNew, rpmNew, 'Color', [0.00 0.45 0.74], 'LineWidth', 1.4);
yline(60, 'k--', '目标 60 rpm', 'LabelHorizontalAlignment', 'left');
xline(2.0, ':', 'Color', [0.4 0.4 0.4], 'LineWidth', 1.2);
xlabel('时间 (s)'); ylabel('转速 (rpm)');
title('衔接瞬间转速对比：改前（加速度50 / IC=0.550） vs 改后（加速度25.87 / IC=0.283）');
legend({'改前', '改后'}, 'Location', 'northwest');
grid on; box off; xlim([0 3.2]);

subplot(2,1,2);
plot(tOldI, iqOld, 'Color', [0.85 0.33 0.10], 'LineWidth', 1.0); hold on;
plot(tNewI, iqNew, 'Color', [0.00 0.45 0.74], 'LineWidth', 1.4);
xline(2.0, ':', 'Color', [0.4 0.4 0.4], 'LineWidth', 1.2);
xlabel('时间 (s)'); ylabel('iq_{ref} (A)');
title('电流给定对比：改前切换后多给 0.26A，改后几乎连续');
legend({'改前', '改后'}, 'Location', 'northwest');
grid on; box off; xlim([0 3.2]);

exportgraphics(fig, fullfile(mdlDir, 'smooth_compare.png'), 'Resolution', 130);
fprintf('\n图已保存: %s\n', fullfile(mdlDir, 'smooth_compare.png'));
