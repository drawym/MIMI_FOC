%% =========================================================================
%  diag_uq.m  (v2)
%  作用：诊断电流环 q 轴电压 uq 在 I/f 强拖段（约 0.3~2.3 s）为何剧烈振荡。
%  做法：挂 To Workspace 探针 -> 跑 4 s 仿真 ->
%        统计 I/f 段与闭环段的均值/标准差/极值 -> 对 uq 做 FFT 找振荡主频
%        -> 顺带算出负载角 delta = 虚拟角 - 编码器角。
%  注意：探针块统一以 DBG_ 开头，脚本结束会删除，模型不保存。
% =========================================================================

clear; clc;

mdlName  = 'speedloop';
loopPath = [mdlName '/FOC_Model/currloop'];
ctrlPath = [loopPath '/idq_Controller'];

%% 1) 清理 base 里与 data dictionary 重名的残留变量
%  否则 Simulink 会报 "符号 'L' 有多个不一致定义"
conflictNames = {'L','Rs','Pn','Udc','Ke','J','B','Flux', ...
                 'spd_kp','spd_ki','curr_d_kp','curr_d_ki','curr_q_kp','curr_q_ki'};
for kName = 1:numel(conflictNames)
    if evalin('base', sprintf('exist(''%s'',''var'')', conflictNames{kName}))
        evalin('base', sprintf('clear %s', conflictNames{kName}));
    end
end

load_system(mdlName);

% 清掉上一次可能残留的探针（例如上次连线失败留下的空探针）
for kPar = 1:2
    parPath = loopPath;
    if kPar == 2, parPath = ctrlPath; end
    staleBlk = find_system(parPath, 'SearchDepth', 1, 'Regexp', 'on', 'Name', '^DBG_');
    for kStale = 1:numel(staleBlk)
        delete_block(staleBlk{kStale});
    end
end

%% 2) 定义探针：{探针名, 所在父系统, 源块名, 源输出端口号}
%  ud/uq 直接从 PID 输出取，避开已被 Scope 占用的 idq_Controller 输出端
%  Park out1 = id 反馈, out2 = iq 反馈
%  Merge out1 = 坐标变换角（I/f 段是虚拟积分角，闭环段是编码器角）
probeList = { ...
    'DBG_ud' , ctrlPath, 'PID Controller1',   1; ...
    'DBG_uq' , ctrlPath, 'PID Controller2',   1; ...
    'DBG_id' , loopPath, 'Park',              1; ...
    'DBG_iq' , loopPath, 'Park',              2; ...
    'DBG_thv', loopPath, 'Merge',             1; ...
    'DBG_the', loopPath, 'Encoder_Theta',     1};

for kProbe = 1:size(probeList, 1)
    probeName = probeList{kProbe, 1};
    parPath   = probeList{kProbe, 2};
    srcBlock  = [parPath '/' probeList{kProbe, 3}];
    srcPortNo = probeList{kProbe, 4};
    probePath = [parPath '/' probeName];

    if isempty(find_system(parPath, 'SearchDepth', 1, 'Name', probeName))
        % 必须指定远离原有连线的坐标：默认位置压在线上会被 Simulink 自动连上，
        % 之后 add_line 就会报“目标端口已有信号线连接”
        probeY = 560 + 90*kProbe;
        add_block('simulink/Sinks/To Workspace', probePath, ...
            'VariableName', probeName, ...
            'SaveFormat',   'Structure With Time', ...
            'SampleTime',   '-1', ...
            'Position',     [420 probeY 540 probeY+36]);
        % 用“局部块名/端口号”的字符串形式连线：同一父系统下分叉才不会报错
        srcLocal = sprintf('%s/%d', probeList{kProbe, 3}, srcPortNo);
        add_line(parPath, srcLocal, [probeName '/1'], 'autorouting', 'on');
        % 连完检查一次，避免“探针没接上”导致后面取到空数组
        dstPortH = get_param(probePath, 'PortHandles');
        if get_param(dstPortH.Inport(1), 'Line') <= 0
            warning('探针 %s 未能连接到 %s', probeName, srcBlock);
        end
    end
end

%% 3) 跑仿真（4 s 覆盖：对齐 + I/f + 切入闭环后的稳态）
warning('off', 'all');       % 屏蔽参数精度损失等无害警告，避免刷屏
simOut = sim(mdlName, 'StopTime', '4.0');
warning('on', 'all');

%% 4) 取数据
fetchSig = @(name) struct('t', simOut.(name).time, ...
                          'y', double(squeeze(simOut.(name).signals.values)));
sigUq  = fetchSig('DBG_uq');
sigUd  = fetchSig('DBG_ud');
sigId  = fetchSig('DBG_id');
sigIq  = fetchSig('DBG_iq');
sigThV = fetchSig('DBG_thv');
sigThE = fetchSig('DBG_the');

% 两个观察窗口：I/f 强拖段 / 闭环稳态段
winIF = sigUq.t >= 0.60 & sigUq.t <= 2.00;
winCL = sigUq.t >= 2.60 & sigUq.t <= 3.90;

%% 5) 基本统计（均值 / 标准差 / 最小值 / 最大值）
fprintf('\n=== 信号统计 ===\n');
fprintf('%-4s | %-38s | %-38s\n', '信号', 'I/f 段 0.6~2.0 s', '闭环段 2.6~3.9 s');
fprintf('%s\n', repmat('-', 1, 84));
allSig = {'uq', sigUq; 'ud', sigUd; 'id', sigId; 'iq', sigIq};
for kSig = 1:size(allSig, 1)
    sNm = allSig{kSig, 1};
    sY  = allSig{kSig, 2}.y;
    if numel(sY) ~= numel(sigUq.t)
        fprintf('%-4s | 探针无数据\n', sNm); continue;
    end
    aY = sY(winIF); bY = sY(winCL);
    fprintf('%-4s | %7.3f %7.3f [%6.3f,%6.3f] | %7.3f %7.3f [%6.3f,%6.3f]\n', ...
        sNm, mean(aY), std(aY), min(aY), max(aY), ...
             mean(bY), std(bY), min(bY), max(bY));
end
fprintf('格式：均值 标准差 [最小值,最大值]，uq/ud 单位 V，id/iq 单位 A\n');

%% 6) 对 uq 在 I/f 段做频谱分析，找振荡主频
segT = sigUq.t(winIF);
segY = sigUq.y(winIF);
fsSample = 1 / mean(diff(segT));

% 去线性趋势：uq 含随转速线性上升的 w*flux 分量，不去掉会淹没振荡峰
coefFit = polyfit(segT, segY, 1);
segY    = segY - polyval(coefFit, segT);

nFFT    = numel(segY);
specMag = abs(fft(segY)) / nFFT * 2;
freqAx  = (0:nFFT-1)' * fsSample / nFFT;
halfIdx = 1:floor(nFFT/2);
[~, ordIdx] = sort(specMag(halfIdx), 'descend');
topIdx = halfIdx(ordIdx(1:5));

fprintf('\n=== uq(I/f 段) 频谱主成分 ===\n');
fprintf('采样率 %.0f Hz，段长 %.2f s，分辨率 %.3f Hz\n', ...
    fsSample, segT(end)-segT(1), fsSample/nFFT);
for kPeak = 1:numel(topIdx)
    fprintf('  第%d峰: %8.2f Hz, 幅值 %6.4f V\n', ...
        kPeak, freqAx(topIdx(kPeak)), specMag(topIdx(kPeak)));
end

%% 7) 负载角 delta = 虚拟角 - 编码器角
dThetaDeg = rad2deg(wrapToPi(sigThV.y - sigThE.y));
fprintf('\n=== 负载角 delta（坐标变换角 - 编码器角）===\n');
fprintf('  I/f 段     : 均值 %7.2f deg, 标准差 %6.2f deg, 范围 [%.1f, %.1f]\n', ...
    mean(dThetaDeg(winIF)), std(dThetaDeg(winIF)), ...
    min(dThetaDeg(winIF)), max(dThetaDeg(winIF)));
wSwitch = sigUq.t >= 2.15 & sigUq.t <= 2.30;
fprintf('  切换前 0.15s: 均值 %7.2f deg\n', mean(dThetaDeg(wSwitch)));

%% 8) 机构转速（由编码器角微分；极对数写死 7 便于统计）
pnPolePairs = 7;
omegaElec = [0; diff(unwrap(sigThE.y))] / mean(diff(sigThE.t));
speedRpm  = filter(ones(200,1)/200, 1, omegaElec / pnPolePairs * 60/(2*pi));
wRun = sigUq.t >= 1.20 & sigUq.t <= 2.00;
fprintf('\n=== 转速（编码器角微分，已 20ms 滑动平均）===\n');
fprintf('  I/f 段 1.2~2.0 s: 均值 %7.2f rpm, 峰峰 %6.2f rpm\n', ...
    mean(speedRpm(wRun)), max(speedRpm(wRun)) - min(speedRpm(wRun)));

%% 9) 拆除探针，不保存模型
for kProbe = 1:size(probeList, 1)
    probeName = probeList{kProbe, 1};
    parPath   = probeList{kProbe, 2};
    if ~isempty(find_system(parPath, 'SearchDepth', 1, 'Name', probeName))
        delete_block([parPath '/' probeName]);
    end
end
fprintf('\n探针已移除，模型未保存。\n');
