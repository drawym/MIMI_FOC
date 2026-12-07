%% =========================================================================
%  diag_plot.m
%  作用：把 Case3 强拖电流 0.5 A / 1.0 A 两种工况下的 uq 与转速画在一起，
%        直观看出"失步"和"正常强拖"的区别。
%  输出：uq_compare.png（保存在本脚本所在目录）
%  收尾：恢复原 iq 给定，拆除探针，模型不保存。
% =========================================================================

clear; clc;

mdlName  = 'speedloop';
loopPath = [mdlName '/FOC_Model/currloop'];
ctrlPath = [loopPath '/idq_Controller'];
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

%% 1) 清残留 + 挂探针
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
    'DBG_iq', loopPath, 'Park',            2};

for kProbe = 1:size(probeList, 1)
    probeName = probeList{kProbe, 1};
    parPath   = probeList{kProbe, 2};
    srcLocal  = sprintf('%s/%d', probeList{kProbe, 3}, probeList{kProbe, 4});
    probePath = [parPath '/' probeName];
    probeY = 900 + 120*kProbe;
    add_block('simulink/Sinks/To Workspace', probePath, ...
        'VariableName', probeName, 'SaveFormat', 'Structure With Time', ...
        'SampleTime', '-1', 'Position', [1400 probeY 1540 probeY+40]);
    portH   = get_param(probePath, 'PortHandles');
    oldLine = get_param(portH.Inport(1), 'Line');
    if oldLine > 0, delete_line(oldLine); end
    add_line(parPath, srcLocal, [probeName '/1'], 'autorouting', 'on');
end

%% 2) 两种工况各跑一次并保存波形
iqTestList = [0.5, 1.0];
dataCase = cell(numel(iqTestList), 1);

warning('off', 'all');
for kCase = 1:numel(iqTestList)
    set_param(iqBlk, 'Value', num2str(iqTestList(kCase)));
    simOut = sim(mdlName, 'StopTime', '3.0');

    tUq = simOut.DBG_uq.time;
    yUq = double(squeeze(simOut.DBG_uq.signals.values));
    tIq = simOut.DBG_iq.time;
    yIq = double(squeeze(simOut.DBG_iq.signals.values));

    spdSig = simOut.logsout{4};
    tSpd = spdSig.Values.Time;
    ySpd = double(squeeze(spdSig.Values.Data)); ySpd = ySpd(:);

    dataCase{kCase} = struct('tUq', tUq, 'yUq', yUq, 'tIq', tIq, 'yIq', yIq, ...
                             'tSpd', tSpd, 'ySpd', ySpd);
end
warning('on', 'all');

%% 3) 恢复原值、拆探针（先收拾干净再画图）
set_param(iqBlk, 'Value', iqOriginal);
for kProbe = 1:size(probeList, 1)
    parPath = probeList{kProbe, 2};
    if ~isempty(find_system(parPath, 'SearchDepth', 1, 'Name', probeList{kProbe, 1}))
        delete_block([parPath '/' probeList{kProbe, 1}]);
    end
end

%% 4) 画图
figH = figure('Color', 'w', 'Position', [100 100 900 620]);

for kCase = 1:numel(iqTestList)
    d = dataCase{kCase};
    wIF = d.tUq >= 0.60 & d.tUq <= 2.00;

    % 上：uq
    subplot(2, 1, 1); hold on;
    plot(d.tUq, d.yUq, 'Color', [0.85 0.10 0.10]*(kCase==1) + [0.10 0.35 0.75]*(kCase==2), ...
        'LineWidth', 0.4);
    % 下：转速
    subplot(2, 1, 2); hold on;
    plot(d.tSpd, d.ySpd, 'Color', [0.85 0.10 0.10]*(kCase==1) + [0.10 0.35 0.75]*(kCase==2), ...
        'LineWidth', 0.8);

    fprintf('iq=%.1f A : uq 标准差 %.3f V, 转速 %.1f~%.1f rpm\n', ...
        iqTestList(kCase), std(d.yUq(wIF)), ...
        min(d.ySpd(d.tSpd>=1.2 & d.tSpd<=2.0)), ...
        max(d.ySpd(d.tSpd>=1.2 & d.tSpd<=2.0)));
end

subplot(2, 1, 1);
xline(2.30, 'k--', 'LineWidth', 0.8); text(2.34, 2.6, '切入闭环', 'FontSize', 9);
grid on; box off;
xlabel('时间 (s)'); ylabel('u_q (V)');
title('q 轴电压 u_q：0.5 A 失步 vs 1.0 A 正常强拖');
legend({'iq = 0.5 A（失步，转子反转）', 'iq = 1.0 A（正常）'}, 'Location', 'northeast');
ylim([-6 6]); xlim([0.3 3.0]);

subplot(2, 1, 2);
xline(2.30, 'k--', 'LineWidth', 0.8); yline(0, 'k:', 'LineWidth', 0.6);
grid on; box off;
xlabel('时间 (s)'); ylabel('转速 (rpm)');
title('机械转速：0.5 A 被负载拖着反转，切闭环后才拉回');
legend({'iq = 0.5 A', 'iq = 1.0 A'}, 'Location', 'southeast');
xlim([0.3 3.0]);

exportgraphics(figH, 'uq_compare.png', 'Resolution', 150);
fprintf('\n图已保存: %s\n', fullfile(pwd, 'uq_compare.png'));
fprintf('iq 给定已恢复为 %s，模型未保存。\n', iqOriginal);
