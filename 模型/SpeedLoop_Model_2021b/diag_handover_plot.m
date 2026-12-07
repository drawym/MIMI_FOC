%% =========================================================================
%  diag_handover_plot.m
%  作用：把"切入闭环瞬间到底发生了什么"画成一张能直接说明问题的图。
%        重点回答：I/f 段的 θ 曲线是虚拟角还是真实转子角？
%                  2 s 处的"突然变快"是角度阶跃，还是真实加速？
%  说明：探针以 DBG_ 开头，脚本结束删除，模型不保存。
% =========================================================================

clear; clc;

mdlName   = 'speedloop';
loopPath  = [mdlName '/FOC_Model/currloop'];
polePairs = 7;

conflictNames = {'L','Rs','Pn','Udc','Ke','J','B','Flux', ...
                 'spd_kp','spd_ki','curr_d_kp','curr_d_ki','curr_q_kp','curr_q_ki'};
for kName = 1:numel(conflictNames)
    if evalin('base', sprintf('exist(''%s'',''var'')', conflictNames{kName}))
        evalin('base', sprintf('clear %s', conflictNames{kName}));
    end
end

load_system(mdlName);

staleBlk = find_system(loopPath, 'SearchDepth', 1, 'Regexp', 'on', 'Name', '^DBG_');
for kStale = 1:numel(staleBlk), delete_block(staleBlk{kStale}); end

% 探针定义：{探针名, 源块名, 源输出端口号}
%  Merge  out1 = 坐标变换角；Encoder_Theta out1 = 编码器角；Park out2 = iq 反馈
probeList = {'DBG_thv','Merge',1; 'DBG_the','Encoder_Theta',1; 'DBG_iq','Park',2};

% 探针坐标必须落在空白区（实测 x=1500 一带为空；x<1300 有块和连线）。
% 若压在已有连线上，Simulink 会自动连接，随后 add_line 报"目标端口已有信号线连接"。
for kProbe = 1:size(probeList,1)
    probeName = probeList{kProbe,1};
    probeTop  = 200 + 80*(kProbe-1);
    add_block('simulink/Sinks/To Workspace', [loopPath '/' probeName], ...
        'VariableName', probeName, 'SaveFormat', 'Structure With Time', ...
        'SampleTime', '-1', 'Position', [1500 probeTop 1630 probeTop+36]);
    add_line(loopPath, sprintf('%s/%d', probeList{kProbe,2}, probeList{kProbe,3}), ...
             [probeName '/1'], 'autorouting', 'on');
end

warning('off','all');
simOut = sim(mdlName, 'StopTime', '3.5');
warning('on','all');

tVec   = double(simOut.DBG_the.time);
thEnc  = unwrap(double(squeeze(simOut.DBG_the.signals.values)));
thVirt = double(squeeze(simOut.DBG_thv.signals.values));
iqFb   = double(squeeze(simOut.DBG_iq.signals.values));
dtS    = mean(diff(tVec));

% 真实转速（编码器角微分 + 5 ms 平均）
wRaw = [0; diff(thEnc)] / dtS / polePairs * 60/(2*pi);
avgK = ones(round(0.005/dtS),1); avgK = avgK/sum(avgK);
nRpm = filter(avgK, 1, wRaw);

% 负载角：虚拟角 - 编码器角
deltaDeg = rad2deg(wrapToPi(thVirt - thEnc));

% 切换点：最后一个 |delta|>10 之后第一次归零
idxIF     = find(abs(deltaDeg) > 10);
idxSwitch = idxIF(end) + find(abs(deltaDeg(idxIF(end):end)) < 2, 1, 'first') - 1;
tSwitch   = tVec(idxSwitch);

fprintf('切换点 t = %.4f s\n', tSwitch);
fprintf('切换前一拍 delta = %.1f deg，theta_vir = %.1f deg，theta_enc = %.1f deg\n', ...
        deltaDeg(idxSwitch-1), rad2deg(mod(thVirt(idxSwitch-1),2*pi)), ...
        rad2deg(mod(thEnc(idxSwitch-1),2*pi)));
fprintf('切换后一拍 theta_vir = %.1f deg（阶跃 %.1f deg）\n', ...
        rad2deg(mod(thVirt(idxSwitch),2*pi)), ...
        rad2deg(thVirt(idxSwitch) - thVirt(idxSwitch-1)));

figH = figure('Visible','off','Position',[80 80 960 780]);

% 图1：全程真实转速 —— 铁证：0~2 s 转子在倒转
subplot(3,1,1);
plot(tVec, nRpm, 'Color',[0.20 0.55 0.86], 'LineWidth',1.2); hold on;
yline(0, 'Color',[0.5 0.5 0.5], 'LineWidth',0.6);
xline(tSwitch, 'k--', 'LineWidth',0.9);
xlim([0 3.5]); ylabel('n (rpm)'); grid on;
text(0.15, -640, 'I/f 段：转子实际在倒转', 'Color',[0.55 0.25 0.10], 'FontSize',10);
text(tSwitch+0.06, 130, '切换后拉回 +60', 'Color',[0.15 0.45 0.70], 'FontSize',10);
title('真实转速（编码器角微分）：I/f 段一直是负的，说明强拖失败');

% 图2：负载角 delta —— 失步时剧烈摆动
subplot(3,1,2);
plot(tVec, deltaDeg, 'Color',[0.85 0.33 0.10], 'LineWidth',0.9);
xline(tSwitch, 'k--', 'LineWidth',0.9);
yline(90, 'Color',[0.6 0.6 0.6], 'LineWidth',0.6);
yline(-90, 'Color',[0.6 0.6 0.6], 'LineWidth',0.6);
xlim([0 3.5]); ylim([-190 190]); ylabel('\delta (deg)'); grid on;
title('负载角 \delta = \theta_v - \theta_e：I/f 段在 ±90° 来回撞，是典型失步');

% 图3：切换点放大 —— 角度阶跃
zoomWin = tVec >= tSwitch-0.03 & tVec <= tSwitch+0.03;
subplot(3,1,3);
plot(tVec(zoomWin), rad2deg(mod(thVirt(zoomWin),2*pi)), 'Color',[0.85 0.33 0.10], 'LineWidth',1.2); hold on;
plot(tVec(zoomWin), rad2deg(mod(thEnc(zoomWin),2*pi)),  'Color',[0.20 0.55 0.86], 'LineWidth',1.2);
xline(tSwitch, 'k--', 'LineWidth',0.9);
ylim([0 380]); ylabel('\theta (deg)'); xlabel('t (s)'); grid on;
legend({'\theta_v 坐标变换角','\theta_e 编码器角'}, 'Location','east');
title('切换点放大 60 ms：\theta_v 在一个采样内从 21° 跳到 268°（基准被硬切）');

print(figH, '-dpng', '-r110', fullfile(pwd,'handover_truth.png'));
close(figH);

staleBlk = find_system(loopPath, 'SearchDepth', 1, 'Regexp', 'on', 'Name', '^DBG_');
for kStale = 1:numel(staleBlk), delete_block(staleBlk{kStale}); end
fprintf('图已保存: %s\n探针已移除，模型未保存。\n', fullfile(pwd,'handover_truth.png'));
