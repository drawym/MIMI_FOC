%% =========================================================================
%  diag_handover.m  (v2)
%  作用：诊断切入闭环（Case 3 -> Case 4）瞬间，"角度看起来突然变快" 是
%        ① 角度基准阶跃（坐标切换造成的假象），还是
%        ② 转子真实超速（转矩冲击造成的真加速）。
%  做法：探针 虚拟角 / 编码器角 / iq 反馈 / iq 给定，
%        在切换点前后逐拍打印角度与角速度，并统计真实转速超调。
%  说明：探针块以 DBG_ 开头，脚本结束全部删除，且不保存模型。
% =========================================================================

clear; clc;

mdlName   = 'speedloop';
loopPath  = [mdlName '/FOC_Model/currloop'];
polePairs = 7;                    % 极对数：电角速度换算机械转速用

%% 1) 清理 base 残留变量（与数据字典重名会报"符号有多个不一致定义"）
conflictNames = {'L','Rs','Pn','Udc','Ke','J','B','Flux', ...
                 'spd_kp','spd_ki','curr_d_kp','curr_d_ki','curr_q_kp','curr_q_ki'};
for kName = 1:numel(conflictNames)
    if evalin('base', sprintf('exist(''%s'',''var'')', conflictNames{kName}))
        evalin('base', sprintf('clear %s', conflictNames{kName}));
    end
end

load_system(mdlName);

% 打印当前工况（Case3 的 iq 给定决定能不能拖动负载，必须先确认）
fprintf('\n=== 当前工况 ===\n');
fprintf('Case3 iq_ref = %s A, id_ref = %s A\n', ...
    get_param([loopPath '/If Action Subsystem3/Constant1'],'Value'), ...
    get_param([loopPath '/If Action Subsystem3/Constant2'],'Value'));
fprintf('加速度常数   = %s, 限幅 = [%s, %s]\n', ...
    get_param([loopPath '/Constant2'],'Value'), ...
    get_param([loopPath '/Saturation'],'LowerLimit'), ...
    get_param([loopPath '/Saturation'],'UpperLimit'));
% 负载转矩与速度给定：判断 I/f 段到底能不能拖得动、目标转速是多少
fprintf('负载转矩     = %s N*m\n', get_param([mdlName '/Constant4'],'Value'));
fprintf('速度给定     = %s rpm\n', get_param([mdlName '/Constant'],'Value'));
% 按 Kt = 1.5*Pn*flux 估算转矩能力，判断 0.5 A 是否够
fprintf('转矩常数估计 = %.5f N*m/A （Pn=7, flux≈0.0035）\n', 1.5*7*0.0035);

% 清掉历史残留探针（含顶层与 currloop 两级）
for kLvl = 1:2
    if kLvl == 1, parPath = mdlName; else, parPath = loopPath; end
    staleBlk = find_system(parPath, 'SearchDepth', 1, 'Regexp', 'on', 'Name', '^DBG_');
    for kStale = 1:numel(staleBlk)
        delete_block(staleBlk{kStale});
    end
end

%% 2) 建立探针：{探针名, 源块名, 源输出端口号}
%  Merge  out1  = 坐标变换实际使用的角度（I/f 段虚拟角，闭环段编码器角）
%  Merge1 out1  = 合并后的 iq 给定（I/f 段是常数，闭环段是速度环输出）
%  Park   out2  = iq 反馈
probeList = { ...
    'DBG_thv' , 'Merge',         1; ...
    'DBG_the' , 'Encoder_Theta', 1; ...
    'DBG_iqfb', 'Park',          2; ...
    'DBG_iqrf', 'Merge1',        1};

% 探针坐标放在实测空白区（x=1500 一带）；x<1300 有块和连线，
% 落点压在线上会被自动连接，随后 add_line 报"目标端口已有信号线连接"。
for kProbe = 1:size(probeList, 1)
    probeName = probeList{kProbe, 1};
    probePath = [loopPath '/' probeName];

    probeTop = 200 + 80 * (kProbe-1);
    add_block('simulink/Sinks/To Workspace', probePath, ...
        'VariableName', probeName, ...
        'SaveFormat',   'Structure With Time', ...
        'SampleTime',   '-1', ...
        'Position',     [1500 probeTop 1630 probeTop+36]);

    % 同一父系统内用"局部块名/端口号"字符串连线（已验证的唯一可靠形式）
    add_line(loopPath, sprintf('%s/%d', probeList{kProbe,2}, probeList{kProbe,3}), ...
             [probeName '/1'], 'autorouting', 'on');
end

%% 3) 跑仿真
warning('off', 'all');
simOut = sim(mdlName, 'StopTime', '3.5');
warning('on', 'all');

% 数据完整性自检：探针若没采到数据，后面的统计会全部失效
for kProbe = 1:size(probeList, 1)
    nSample = numel(simOut.(probeList{kProbe,1}).time);
    if nSample < 100
        error('探针 %s 只采到 %d 点，连线或采样设置有问题', probeList{kProbe,1}, nSample);
    end
end

%% 4) 取数据
tVec   = double(simOut.DBG_the.time);
thEnc  = unwrap(double(squeeze(simOut.DBG_the.signals.values)));   % 编码器角，连续化
thVirt = double(squeeze(simOut.DBG_thv.signals.values));           % 坐标变换角，保留跳变
iqFb   = double(squeeze(simOut.DBG_iqfb.signals.values));
iqRef  = double(squeeze(simOut.DBG_iqrf.signals.values));
dtSample = mean(diff(tVec));

% 负载角 delta：切换前约 -57 度，切换后应归零（若角度源确实切成编码器）
deltaDeg = rad2deg(wrapToPi(thVirt - thEnc));

%% 5) 定位切换点
%  注意：t=0 时虚拟角与编码器角都为 0，delta 天然为 0，不能直接用"delta 归零"判据。
%  正确做法：先找"最后一个 delta 明显非零"的拍（I/f 段结束），再往后找第一次归零。
idxIF = find(abs(deltaDeg) > 10);           % I/f 段 delta 约为 -57 度
if isempty(idxIF)
    error('全程未出现 delta>10 deg，I/f 段可能没跑起来（检查 Case3 的 iq 给定）');
end
idxLastIF = idxIF(end);
idxZeroAfter = find(abs(deltaDeg(idxLastIF:end)) < 2, 1, 'first');
if isempty(idxZeroAfter)
    idxSwitch = idxLastIF + 1;              % 兜底：按 I/f 段最后一拍算
    warning('delta 在 I/f 段之后未归零，切换后角度源可能不是编码器角');
else
    idxSwitch = idxLastIF + idxZeroAfter - 1;
end
tSwitch = tVec(idxSwitch);

% 全程速度概览，便于判断工况是否正常
fprintf('\n=== 全程速度概览（编码器角微分，20 ms 平均）===\n');
wEncAll0 = [0; diff(thEnc)] / dtSample / polePairs * 60/(2*pi);
wAvg0 = ones(round(0.02/dtSample),1); wAvg0 = wAvg0/sum(wAvg0);
wEnc0 = filter(wAvg0, 1, wEncAll0);
for tq = [0.3 0.6 1.0 1.4 1.8 2.1 2.3 2.5 2.8 3.2 3.45]
    [~, ix] = min(abs(tVec - tq));
    fprintf('  t=%4.2f s  n=%8.2f rpm  delta=%7.2f deg\n', tVec(ix), wEnc0(ix), deltaDeg(ix));
end

fprintf('\n=== 切换点 ===\n');
fprintf('t = %.4f s（第 %d 拍）\n', tSwitch, idxSwitch);
fprintf('切换前 delta = %.2f deg，切换后 delta = %.2f deg\n', ...
        deltaDeg(max(idxSwitch-1,1)), deltaDeg(min(idxSwitch+3,numel(deltaDeg))));

%% 6) 切换点前后逐拍明细
%  判据：若某拍角速度出现天文数字（>10000 rpm），说明是角度阶跃，不是真加速
fprintf('\n=== 切换点前后逐拍明细 ===\n');
fprintf('%8s | %10s %10s %9s | %12s %12s\n', ...
        't(s)', 'theta_vir', 'theta_enc', 'delta', 'd_vir(rpm)', 'd_enc(rpm)');
fprintf('%s\n', repmat('-', 1, 78));
for k = (idxSwitch-5):(idxSwitch+10)
    if k < 2 || k > numel(tVec), continue; end
    wVirt = (thVirt(k) - thVirt(k-1)) / dtSample / polePairs * 60/(2*pi);
    wEnc  = (thEnc(k)  - thEnc(k-1))  / dtSample / polePairs * 60/(2*pi);
    fprintf('%8.4f | %10.2f %10.2f %9.2f | %12.1f %12.1f\n', ...
            tVec(k), rad2deg(mod(thVirt(k),2*pi)), rad2deg(mod(thEnc(k),2*pi)), ...
            deltaDeg(k), wVirt, wEnc);
end

%% 7) 真实转速统计（编码器角微分 + 5 ms 滑动平均）
wEncAll = [0; diff(thEnc)] / dtSample / polePairs * 60/(2*pi);
winAvg  = ones(round(0.005/dtSample),1); winAvg = winAvg / sum(winAvg);
wEncF   = filter(winAvg, 1, wEncAll);

wPreWin  = tVec >= tSwitch-0.15 & tVec < tSwitch;
wPostWin = tVec >= tSwitch     & tVec <= tSwitch+1.0;
wSteady  = tVec >= tSwitch+1.2;

speedPre    = mean(wEncF(wPreWin));
speedPeak   = max(wEncF(wPostWin));
speedSteady = mean(wEncF(wSteady));

fprintf('\n=== 真实转速统计（编码器角微分，5 ms 平均）===\n');
fprintf('切换前 0.15 s 均值 : %8.2f rpm\n', speedPre);
fprintf('切换后峰值         : %8.2f rpm\n', speedPeak);
fprintf('最终稳态           : %8.2f rpm\n', speedSteady);
fprintf('超调量             : %8.2f rpm (%+.1f%%)\n', ...
        speedPeak - speedSteady, (speedPeak - speedSteady)/speedSteady*100);

[~, idxPeak] = max(wEncF .* (tVec >= tSwitch));
fprintf('峰值时刻           : 切入后 %5.0f ms\n', (tVec(idxPeak)-tSwitch)*1000);
idxSettle = find(abs(wEncF - speedSteady) > 0.02*speedSteady & tVec > tVec(idxPeak), 1, 'first');
if isempty(idxSettle)
    fprintf('回落               : 1 s 内已进入 ±2%% 带\n');
else
    fprintf('回落               : 切入后 %5.0f ms 进入 ±2%% 带\n', (tVec(idxSettle)-tSwitch)*1000);
end

%% 8) iq 在切换点的行为（转矩冲击的直接证据）
fprintf('\n=== iq 在切换点附近 ===\n');
fprintf('  切换前 10 ms : iq_ref = %6.3f A, iq_fb = %6.3f A\n', ...
        mean(iqRef(tVec>=tSwitch-0.012 & tVec<tSwitch)), ...
        mean(iqFb (tVec>=tSwitch-0.012 & tVec<tSwitch)));
fprintf('  切换后 10 ms : iq_ref = %6.3f A, iq_fb = %6.3f A\n', ...
        mean(iqRef(tVec>=tSwitch & tVec<=tSwitch+0.01)), ...
        mean(iqFb (tVec>=tSwitch & tVec<=tSwitch+0.01)));
fprintf('  切换后峰值   : iq_fb = %6.3f A\n', max(iqFb(tVec>=tSwitch & tVec<=tSwitch+0.5)));
fprintf('  切换前峰值   : iq_fb = %6.3f A\n', max(iqFb(tVec>=tSwitch-0.5 & tVec<tSwitch)));

%% 9) 出图
figH = figure('Visible','off','Position',[100 100 940 760]);

subplot(3,1,1);
plot(tVec, rad2deg(thVirt), 'Color',[0.85 0.33 0.10], 'LineWidth',0.9); hold on;
plot(tVec, rad2deg(thEnc),  'Color',[0.20 0.60 0.86], 'LineWidth',0.9);
xline(tSwitch, 'k--', 'LineWidth',0.8);
xlim([tSwitch-0.4, tSwitch+0.6]); ylabel('\theta (deg, 连续)'); grid on;
legend({'\theta_v 坐标变换角','\theta_e 编码器角'}, 'Location','northwest');
title('角度：切换瞬间是否出现竖直阶跃');

subplot(3,1,2);
plot(tVec, wEncF, 'Color',[0.20 0.60 0.86], 'LineWidth',1.2); hold on;
yline(speedSteady, 'k:', 'LineWidth',0.8);
xline(tSwitch, 'k--', 'LineWidth',0.8);
xlim([tSwitch-0.4, tSwitch+0.6]); ylabel('n (rpm)'); grid on;
legend({'真实转速','稳态值'}, 'Location','northwest');
title('真实转速：是否出现超调隆起（真加速）');

subplot(3,1,3);
plot(tVec, iqRef, 'Color',[0.65 0.35 0.10], 'LineWidth',1.0); hold on;
plot(tVec, iqFb , 'Color',[0.20 0.60 0.86], 'LineWidth',0.9);
xline(tSwitch, 'k--', 'LineWidth',0.8);
xlim([tSwitch-0.4, tSwitch+0.6]); ylabel('i_q (A)'); xlabel('t (s)'); grid on;
legend({'iq\_ref','iq\_fb'}, 'Location','northwest');
title('iq：切换瞬间的转矩冲击');

print(figH, '-dpng', '-r110', fullfile(pwd,'handover_transient.png'));
close(figH);
fprintf('\n图已保存: %s\n', fullfile(pwd,'handover_transient.png'));

%% 10) 拆除探针，不保存模型
for kProbe = 1:size(probeList, 1)
    probePath = [loopPath '/' probeList{kProbe,1}];
    if ~isempty(find_system(loopPath, 'SearchDepth', 1, 'Name', probeList{kProbe,1}))
        delete_block(probePath);
    end
end
fprintf('探针已移除，模型未保存。\n');
