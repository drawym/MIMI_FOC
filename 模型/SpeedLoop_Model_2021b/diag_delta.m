%% =========================================================================
%  diag_delta.m
%  作用：在 iq=1.0 A 正常强拖时，实测坐标变换角与编码器角的相位差，
%        用来确定转矩与负载角的关系式到底该用 sin 还是 cos。
%  做法：挂 2 路探针(变换角/编码器角) -> 跑 2.2 s -> 取 1.5~2.1 s 中位数
%  收尾：恢复 iq 原值，拆探针，不保存模型。
% =========================================================================

clear; clc;

mdlName  = 'speedloop';
loopPath = [mdlName '/FOC_Model/currloop'];
iqBlk    = [loopPath '/If Action Subsystem3/Constant1'];

conflictNames = {'L','Rs','Pn','Udc','Ke','J','B','Flux', ...
                 'spd_kp','spd_ki','curr_d_kp','curr_d_ki','curr_q_kp','curr_q_ki'};
for kName = 1:numel(conflictNames)
    if evalin('base', sprintf('exist(''%s'',''var'')', conflictNames{kName}))
        evalin('base', sprintf('clear %s', conflictNames{kName}));
    end
end

load_system(mdlName);
iqOriginal = get_param(iqBlk, 'Value');
set_param(iqBlk, 'Value', '1.0');          % 用能拖动的工况测

% 清残留探针
staleBlk = find_system(loopPath, 'SearchDepth', 1, 'Regexp', 'on', 'Name', '^DBG_');
for kStale = 1:numel(staleBlk), delete_block(staleBlk{kStale}); end

probeList = {'DBG_thv', 'Merge', 1; 'DBG_the', 'Encoder_Theta', 1};
for kProbe = 1:size(probeList, 1)
    probeName = probeList{kProbe, 1};
    srcLocal  = sprintf('%s/%d', probeList{kProbe, 2}, probeList{kProbe, 3});
    probePath = [loopPath '/' probeName];
    probeY = 900 + 120*kProbe;
    add_block('simulink/Sinks/To Workspace', probePath, ...
        'VariableName', probeName, 'SaveFormat', 'Structure With Time', ...
        'SampleTime', '-1', 'Position', [1400 probeY 1540 probeY+40]);
    portH   = get_param(probePath, 'PortHandles');
    oldLine = get_param(portH.Inport(1), 'Line');
    if oldLine > 0, delete_line(oldLine); end
    add_line(loopPath, srcLocal, [probeName '/1'], 'autorouting', 'on');
end

warning('off', 'all');
simOut = sim(mdlName, 'StopTime', '2.2');
warning('on', 'all');

tTh  = simOut.DBG_thv.time;
thV  = double(squeeze(simOut.DBG_thv.signals.values));
thE  = double(squeeze(simOut.DBG_the.signals.values));
dDeg = rad2deg(wrapToPi(thV - thE));

wSteady = tTh >= 1.50 & tTh <= 2.10;
fprintf('\n=== iq = 1.0 A 强拖段相位差 (变换角 - 编码器角) ===\n');
fprintf('  中位数 %.2f deg, 均值 %.2f deg, 标准差 %.2f deg\n', ...
    median(dDeg(wSteady)), mean(dDeg(wSteady)), std(dDeg(wSteady)));
fprintf('  范围 [%.1f, %.1f] deg\n', min(dDeg(wSteady)), max(dDeg(wSteady)));

ktValue = 0.03753;
fprintf('\n判据：T=0.02 N*m, I=1.0 A  ->  T/(Kt*I) = %.4f\n', 0.02/(ktValue*1.0));
fprintf('  若 T = Kt*I*sin(d)，则 d = %.2f deg\n', asind(0.02/(ktValue*1.0)));
fprintf('  若 T = Kt*I*cos(d)，则 d = %.2f deg\n', acosd(0.02/(ktValue*1.0)));

set_param(iqBlk, 'Value', iqOriginal);
for kProbe = 1:size(probeList, 1)
    if ~isempty(find_system(loopPath, 'SearchDepth', 1, 'Name', probeList{kProbe, 1}))
        delete_block([loopPath '/' probeList{kProbe, 1}]);
    end
end
fprintf('\niq 已恢复为 %s，探针已移除，模型未保存。\n', iqOriginal);
