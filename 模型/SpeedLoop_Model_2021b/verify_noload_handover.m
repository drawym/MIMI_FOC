%% verify_noload_handover.m
% 空载切闭环验证：临时探针 -> 仿真 -> 统计 -> 删除探针（不保存模型结构变更）
mdlDir = fileparts(mfilename('fullpath'));
cd(mdlDir);

mdl = 'speedloop';
cl  = [mdl '/FOC_Model/currloop'];
polePairs = 7;

conflictNames = {'L','Rs','Pn','Udc','Ke','J','B','Flux','flux', ...
    'spd_kp','spd_ki','curr_d_kp','curr_d_ki','curr_q_kp','curr_q_ki','CurrKp','CurrKi'};
for k = 1:numel(conflictNames)
    if evalin('base', sprintf('exist(''%s'',''var'')', conflictNames{k}))
        evalin('base', sprintf('clear %s', conflictNames{k}));
    end
end

load_system(mdl);

% 清理残留探针
stale = find_system(cl, 'SearchDepth', 1, 'Regexp', 'on', 'Name', '^DBG_');
for k = 1:numel(stale)
    try
        ph = get_param(stale{k}, 'PortHandles');
        ln = get_param(ph.Inport(1), 'Line');
        if ln > 0, delete_line(ln); end
    catch
    end
    delete_block(stale{k});
end

probeList = { ...
    'DBG_state', 'Chart',          1; ...
    'DBG_thv',   'Merge',          1; ...
    'DBG_iqrf',  'Merge1',         1; ...
    'DBG_iqfb',  'Park',           2; ...
    'DBG_the',   'Encoder_Theta',  1};

for k = 1:size(probeList, 1)
    name = probeList{k,1};
    bp = [cl '/' name];
    y = 80 + 90*(k-1);
    add_block('simulink/Sinks/To Workspace', bp, ...
        'VariableName', name, ...
        'SaveFormat', 'Structure With Time', ...
        'SampleTime', '-1', ...
        'Position', [1700 y 1850 y+40]);
    % 用端口句柄连线，避免字符串连线撞到已有目标
    srcBlk = [cl '/' probeList{k,2}];
    sph = get_param(srcBlk, 'PortHandles');
    dph = get_param(bp, 'PortHandles');
    add_line(cl, sph.Outport(probeList{k,3}), dph.Inport(1), 'autorouting', 'on');
end

fprintf('SIM start...\n');
wstate = warning('off', 'all');
simOut = sim(mdl, 'StopTime', '8', 'ReturnWorkspaceOutputs', 'on');
warning(wstate);
fprintf('SIM done\n');

t = simOut.DBG_state.time;
st = double(squeeze(simOut.DBG_state.signals.values));
the = unwrap(double(squeeze(simOut.DBG_the.signals.values)));
thv = double(squeeze(simOut.DBG_thv.signals.values));
iqrf = double(squeeze(simOut.DBG_iqrf.signals.values));
iqfb = double(squeeze(simOut.DBG_iqfb.signals.values));
dt = mean(diff(t));
wenc = [0; diff(the)] / dt / polePairs * 60/(2*pi);
nwin = max(1, round(0.02/dt));
wencf = filter(ones(nwin,1)/nwin, 1, wenc);
delta = rad2deg(atan2(sin(thv - the), cos(thv - the)));

idx4 = find(st >= 3.5, 1, 'first');
if isempty(idx4)
    error('未进入闭环, max state=%.1f', max(st));
end
tsw = t(idx4);
fprintf('Closed-loop at t=%.3f s\n', tsw);

for tq = [0.5 2.0 3.0 4.0 4.5 4.7 4.8 5.0 5.5 6.5 7.5]
    [~, ix] = min(abs(t - tq));
    fprintf('t=%4.2f st=%.0f n=%7.1f iqref=%6.3f iqfb=%6.3f dlt=%6.1fdeg\n', ...
        t(ix), st(ix), wencf(ix), iqrf(ix), iqfb(ix), delta(ix));
end

pre = t >= tsw-0.1 & t < tsw;
post = t >= tsw & t <= tsw+0.5;
late = t >= tsw+1.5 & t <= tsw+2.5;
fprintf('SUMMARY n_pre=%.1f n_peak_0.5s=%.1f n_late=%.1f\n', ...
    mean(wencf(pre)), max(wencf(post)), mean(wencf(late)));
fprintf('iqref pre=%.3f post10ms=%.3f |iq|peak=%.3f\n', ...
    mean(iqrf(pre)), mean(iqrf(t>=tsw & t<=tsw+0.01)), max(abs(iqrf(post))));
pass = (max(wencf(post)) < 120) && (abs(mean(wencf(late)) - 60) < 15);
fprintf('PASS=%d\n', pass);

% 拆探针
for k = 1:size(probeList, 1)
    bp = [cl '/' probeList{k,1}];
    if ~isempty(find_system(cl, 'SearchDepth', 1, 'Name', probeList{k,1}))
        ph = get_param(bp, 'PortHandles');
        try, delete_line(get_param(ph.Inport(1), 'Line')); catch, end
        delete_block(bp);
    end
end
fprintf('probes removed\n');
