%% =========================================================================
%  diag_cmp.m
%  作用：对比 Case3 强拖电流取 0.5 A 与 1.0 A 时，I/f 段是否失步、uq 振荡多大。
%  做法：临时改 If Action Subsystem3/Constant1，跑两种工况，统计 iq/uq/转速，
%        并用 FFT 找出 uq 的振荡频率（失步时它等于滑差频率）。
%  收尾：恢复原值，拆除探针，模型不保存。
% =========================================================================

clear; clc;

mdlName  = 'speedloop';
loopPath = [mdlName '/FOC_Model/currloop'];
ctrlPath = [loopPath '/idq_Controller'];
iqBlk    = [loopPath '/If Action Subsystem3/Constant1'];   % Case3 的 iq 给定
spdBlock = [loopPath '/SpeedReset'];                        % 占位，未使用

% 清理 base 中与字典同名的变量
conflictNames = {'L','Rs','Pn','Udc','Ke','J','B','Flux', ...
                 'spd_kp','spd_ki','curr_d_kp','curr_d_ki','curr_q_kp','curr_q_ki'};
for kName = 1:numel(conflictNames)
    if evalin('base', sprintf('exist(''%s'',''var'')', conflictNames{kName}))
        evalin('base', sprintf('clear %s', conflictNames{kName}));
    end
end

load_system(mdlName);
iqOriginal = get_param(iqBlk, 'Value');   % 记住原值，结束时恢复

%% 1) 清掉残留探针，重新挂 4 路
for kPar = 1:2
    parPath = loopPath;
    if kPar == 2, parPath = ctrlPath; end
    staleBlk = find_system(parPath, 'SearchDepth', 1, 'Regexp', 'on', 'Name', '^DBG_');
    for kStale = 1:numel(staleBlk)
        delete_block(staleBlk{kStale});
    end
end

probeList = { ...
    'DBG_uq', ctrlPath, 'PID Controller2', 1; ...
    'DBG_iq', loopPath, 'Park',            2; ...
    'DBG_iqref', loopPath, 'Merge1',       1};

for kProbe = 1:size(probeList, 1)
    probeName = probeList{kProbe, 1};
    parPath   = probeList{kProbe, 2};
    srcLocal  = sprintf('%s/%d', probeList{kProbe, 3}, probeList{kProbe, 4});
    probePath = [parPath '/' probeName];
    % 坐标必须远离原有连线，否则新块会被自动连上，add_line 报“目标端口已有连线”
    probeY = 900 + 120*kProbe;
    add_block('simulink/Sinks/To Workspace', probePath, ...
        'VariableName', probeName, 'SaveFormat', 'Structure With Time', ...
        'SampleTime', '-1', 'Position', [1400 probeY 1540 probeY+40]);
    % 万一仍被自动连上，先断开再手动连，保证只连到源信号
    portH = get_param(probePath, 'PortHandles');
    oldLine = get_param(portH.Inport(1), 'Line');
    if oldLine > 0
        delete_line(oldLine);
    end
    add_line(parPath, srcLocal, [probeName '/1'], 'autorouting', 'on');
end

%% 2) 两种 iq 给定各跑一次
iqTestList = [0.5, 1.0];
resultUqStd  = zeros(size(iqTestList));
resultIqMean = zeros(size(iqTestList));
resultSpdMin = zeros(size(iqTestList));
resultSpdMax = zeros(size(iqTestList));
resultSlipHz = zeros(size(iqTestList));

warning('off', 'all');
for kCase = 1:numel(iqTestList)
    set_param(iqBlk, 'Value', num2str(iqTestList(kCase)));

    simOut = sim(mdlName, 'StopTime', '3.0');

    sigUq = struct('t', simOut.DBG_uq.time, 'y', double(squeeze(simOut.DBG_uq.signals.values)));
    sigIq = struct('t', simOut.DBG_iq.time, 'y', double(squeeze(simOut.DBG_iq.signals.values)));
    spdSig = simOut.logsout{4};                      % 模型自带的转速记录
    tSpd = spdSig.Values.Time;
    ySpd = double(squeeze(spdSig.Values.Data)); ySpd = ySpd(:);

    wIF  = sigUq.t >= 0.60 & sigUq.t <= 2.00;
    wSpd = tSpd    >= 1.20 & tSpd    <= 2.00;

    resultUqStd(kCase)  = std(sigUq.y(wIF));
    resultIqMean(kCase) = mean(sigIq.y(wIF));
    resultSpdMin(kCase) = min(ySpd(wSpd));
    resultSpdMax(kCase) = max(ySpd(wSpd));

    % uq 频谱：失步时主频 = 滑差频率 = |转子电频率 - 虚拟角频率|
    segT = sigUq.t(wIF); segY = sigUq.y(wIF);
    segY = segY - polyval(polyfit(segT, segY, 1), segT);
    nFFT = numel(segY);
    mag  = abs(fft(segY)) / nFFT * 2;
    fAx  = (0:nFFT-1)' * (1/mean(diff(segT))) / nFFT;
    [~, kMax] = max(mag(1:floor(nFFT/2)));
    resultSlipHz(kCase) = fAx(kMax);
end
warning('on', 'all');

%% 3) 结果汇总
fprintf('\n=== Case3 强拖电流对比 ===\n');
fprintf('%-8s | %-10s | %-12s | %-20s | %-10s\n', ...
    'iq(A)', 'iq实测均值', 'uq 标准差(V)', '转速范围(rpm)', 'uq 主频(Hz)');
fprintf('%s\n', repmat('-', 1, 72));
for kCase = 1:numel(iqTestList)
    fprintf('%-8.2f | %-10.3f | %-12.3f | [%8.1f, %8.1f] | %-10.2f\n', ...
        iqTestList(kCase), resultIqMean(kCase), resultUqStd(kCase), ...
        resultSpdMin(kCase), resultSpdMax(kCase), resultSlipHz(kCase));
end
fprintf(['判据：转子电频率 = 转速/60*7；虚拟角频率约 3.5 Hz（1.3 s 处）。\n' ...
         '     两者之和≈uq主频 → 说明 dq 坐标系里看到的是滑差反电动势。\n']);

% 理论核对：0.02 N·m 需要多少电流
ktValue = 0.03753;   % 由 Ke=4.54 Vpk_LL/krpm 反算：1.5*Pn*lambda
fprintf('\n0.02 N*m 静态所需 iq（δ=0，理想）= %.3f A\n', 0.02/ktValue);
fprintf('考虑 Δ=57deg 负载角时所需 iq = %.3f A\n', 0.02/ktValue/cosd(57));

%% 4) 恢复原值并拆探针
set_param(iqBlk, 'Value', iqOriginal);
for kProbe = 1:size(probeList, 1)
    probePath = [probeList{kProbe, 2} '/' probeList{kProbe, 1}];
    if ~isempty(find_system(probeList{kProbe, 2}, 'SearchDepth', 1, ...
            'Name', probeList{kProbe, 1}))
        delete_block(probePath);
    end
end
fprintf('\niq 给定已恢复为 %s，探针已移除，模型未保存。\n', iqOriginal);
