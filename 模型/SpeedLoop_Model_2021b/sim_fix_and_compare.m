% sim_fix_and_compare.m  - backup already exists as *.bak-20261209-sim
mdlDir = 'D:\100W\MY_PRO\MIMI-FOC\模型\SpeedLoop_Model_2021b';
outDir = fullfile(mdlDir, 'sim_compare_20261209');
if ~exist(outDir, 'dir'); mkdir(outDir); end
cd(mdlDir);

%% ========== helper: write params ==========
paramFile = fullfile(outDir, 'params_log.txt');
fidLog = fopen(paramFile, 'w');

%% ========== BEFORE snapshot from backup into outDir ==========
copyfile(fullfile(mdlDir,'speedloop.slx.bak-20261209-sim'), fullfile(outDir,'speedloop.slx'));
copyfile(fullfile(mdlDir,'speedloop.sldd.bak-20261209-sim'), fullfile(outDir,'speedloop.sldd'));
cd(outDir);
load_system('speedloop');
set_param('speedloop','DataDictionary','speedloop.sldd');
dd = Simulink.data.dictionary.open(fullfile(outDir,'speedloop.sldd'));
sec = getSection(dd,'Design Data');
pmsm = 'speedloop/Surface Mount PMSM1';
fprintf(fidLog, '=== BEFORE ===\n');
names = {'Rs','L','Pn','Ke','Udc','CurrKp','CurrKi','spd_kp','spd_ki'};
for i=1:numel(names)
  e = find(sec,'Name',names{i});
  v = getValue(e);
  fprintf(fidLog, 'DD %s = %s\n', names{i}, mat2str(v.Value,10));
end
fprintf(fidLog, 'PMSM KConstText=%s\n', get_param(pmsm,'KConstText'));
fprintf(fidLog, 'PMSM lambda_pm_calc=%s\n', get_param(pmsm,'lambda_pm_calc'));
fprintf(fidLog, 'PMSM Ldq=%s\n', get_param(pmsm,'Ldq'));
fprintf(fidLog, 'Align id=%s\n', get_param('speedloop/FOC_Model/currloop/If Action Subsystem1/Constant2','Value'));
fprintf(fidLog, 'IF iq=%s\n', get_param('speedloop/FOC_Model/currloop/If Action Subsystem3/Constant1','Value'));
fprintf(fidLog, 'spd will come from DD\n');

% Configure scopes to log to workspace
scopes = {'speedloop/Scope1','speedloop/Scope2','speedloop/Scope3'};
for i=1:numel(scopes)
  try
    set_param(scopes{i}, 'SaveToWorkspace', 'on');
    set_param(scopes{i}, 'SaveName', sprintf('scope%d_%s', i, 'before'));
    set_param(scopes{i}, 'DataFormat', 'StructureWithTime');
    set_param(scopes{i}, 'LimitDataPoints', 'off');
  catch ME
    fprintf(fidLog, 'scope cfg fail %s: %s\n', scopes{i}, ME.message);
  end
end

% Also log Motor_state / SpeedFd if they are root-level logged signals - enable SignalLogging
set_param('speedloop','StopTime','4');
set_param('speedloop','ReturnWorkspaceOutputs','on');
set_param('speedloop','SaveOutput','on');
set_param('speedloop','SaveFormat','Dataset');

fprintf('SIM BEFORE start\n');
try
  beforeOut = sim('speedloop');
  save(fullfile(outDir,'before_out.mat'), 'beforeOut');
  fprintf('SIM BEFORE ok\n');
catch ME
  fprintf(fidLog, 'BEFORE SIM FAIL: %s\n', getReport(ME,'basic'));
  fprintf('BEFORE SIM FAIL: %s\n', ME.message);
  beforeOut = [];
end
bdclose('all');
try, close(dd); catch, end

%% ========== APPLY CHANGES to real model in mdlDir ==========
cd(mdlDir);
load_system('speedloop');
set_param('speedloop','DataDictionary','speedloop.sldd');
dd = Simulink.data.dictionary.open(fullfile(mdlDir,'speedloop.sldd'));
sec = getSection(dd,'Design Data');
pmsm = 'speedloop/Surface Mount PMSM1';

% 1) DD L -> 0.00086
eL = find(sec,'Name','L');
pL = getValue(eL);
oldL = pL.Value;
pL.Value = single(0.00086);
setValue(eL, pL);
fprintf(fidLog, 'CHANGE DD L %g -> %g\n', oldL, pL.Value);

% 2) Plant Ldq -> phase inductance
oldLdq = get_param(pmsm,'Ldq');
set_param(pmsm,'Ldq','[0.00086 0.00086]');
fprintf(fidLog, 'CHANGE PMSM Ldq %s -> %s\n', oldLdq, get_param(pmsm,'Ldq'));

% 3) Flux mode + 0.0035 Wb
oldText = get_param(pmsm,'KConstText');
oldCalc = get_param(pmsm,'lambda_pm_calc');
set_param(pmsm,'KConstText','Permanent flux linkage constant (lambda_pm):');
% Ensure lambda_pm resolves: create DD flux if missing, else set numeric
eFlux = find(sec,'Name','flux');
if isempty(eFlux)
  fluxParam = Simulink.Parameter(single(0.0035));
  fluxParam.CoderInfo.StorageClass = 'ExportedGlobal';
  fluxParam.DataType = 'single';
  addEntry(sec,'flux',fluxParam);
  fprintf(fidLog, 'ADD DD flux = 0.0035\n');
else
  pF = getValue(eFlux);
  if isa(pF,'Simulink.Parameter')
    pF.Value = single(0.0035);
    setValue(eFlux, pF);
  else
    setValue(eFlux, single(0.0035));
  end
  fprintf(fidLog, 'SET DD flux = 0.0035\n');
end
set_param(pmsm,'KConst','lambda_pm');
set_param(pmsm,'lambda_pm','flux');
% Force calc refresh by reading
fprintf(fidLog, 'CHANGE KConstText %s -> %s\n', oldText, get_param(pmsm,'KConstText'));
fprintf(fidLog, 'CHANGE lambda_pm_calc %s -> %s\n', oldCalc, get_param(pmsm,'lambda_pm_calc'));
fprintf(fidLog, 'KEEP DD Ke = 4.54 (unused by plant now, retained for reference)\n');

% 4) Align id 1 -> 0.5 (rated)
blkA = 'speedloop/FOC_Model/currloop/If Action Subsystem1/Constant2';
oldA = get_param(blkA,'Value');
set_param(blkA,'Value','0.5');
fprintf(fidLog, 'CHANGE Align id %s -> %s\n', oldA, get_param(blkA,'Value'));

% 5) I/f iq 0.3 -> 0.5
blkI = 'speedloop/FOC_Model/currloop/If Action Subsystem3/Constant1';
oldI = get_param(blkI,'Value');
set_param(blkI,'Value','0.5');
fprintf(fidLog, 'CHANGE IF iq %s -> %s\n', oldI, get_param(blkI,'Value'));

% 6) Modest speed-loop bump (~4x), still conservative
eKp = find(sec,'Name','spd_kp');
eKi = find(sec,'Name','spd_ki');
pKp = getValue(eKp); pKi = getValue(eKi);
oldKp = pKp.Value; oldKi = pKi.Value;
pKp.Value = single(0.00104);  % 0.00026*4
pKi.Value = single(0.00832);  % 0.00208*4
setValue(eKp, pKp); setValue(eKi, pKi);
fprintf(fidLog, 'CHANGE spd_kp %g -> %g\n', oldKp, pKp.Value);
fprintf(fidLog, 'CHANGE spd_ki %g -> %g\n', oldKi, pKi.Value);

% Save
save_system('speedloop');
saveChanges(dd);
fprintf(fidLog, 'SAVED speedloop.slx and speedloop.sldd\n');

%% AFTER params
fprintf(fidLog, '=== AFTER ===\n');
for i=1:numel(names)
  e = find(sec,'Name',names{i});
  v = getValue(e);
  fprintf(fidLog, 'DD %s = %s\n', names{i}, mat2str(v.Value,10));
end
eFlux = find(sec,'Name','flux');
if ~isempty(eFlux)
  v = getValue(eFlux);
  if isa(v,'Simulink.Parameter'); vv=v.Value; else; vv=v; end
  fprintf(fidLog, 'DD flux = %s\n', mat2str(vv,10));
end
fprintf(fidLog, 'PMSM KConstText=%s\n', get_param(pmsm,'KConstText'));
fprintf(fidLog, 'PMSM KConst=%s\n', get_param(pmsm,'KConst'));
fprintf(fidLog, 'PMSM lambda_pm=%s\n', get_param(pmsm,'lambda_pm'));
fprintf(fidLog, 'PMSM lambda_pm_calc=%s\n', get_param(pmsm,'lambda_pm_calc'));
fprintf(fidLog, 'PMSM Ldq=%s\n', get_param(pmsm,'Ldq'));
fprintf(fidLog, 'Align id=%s\n', get_param(blkA,'Value'));
fprintf(fidLog, 'IF iq=%s\n', get_param(blkI,'Value'));

% Configure scopes for after
for i=1:numel(scopes)
  try
    set_param(scopes{i}, 'SaveToWorkspace', 'on');
    set_param(scopes{i}, 'SaveName', sprintf('scope%d_%s', i, 'after'));
    set_param(scopes{i}, 'DataFormat', 'StructureWithTime');
    set_param(scopes{i}, 'LimitDataPoints', 'off');
  catch
  end
end
set_param('speedloop','StopTime','4');
set_param('speedloop','ReturnWorkspaceOutputs','on');

fprintf('SIM AFTER start\n');
try
  afterOut = sim('speedloop');
  save(fullfile(outDir,'after_out.mat'), 'afterOut');
  fprintf('SIM AFTER ok\n');
catch ME
  fprintf(fidLog, 'AFTER SIM FAIL: %s\n', getReport(ME,'basic'));
  fprintf('AFTER SIM FAIL: %s\n', ME.message);
  afterOut = [];
end

%% Plot helper using Scope workspace vars or Dataset
function_dir = outDir; %#ok<NASGU>
% Plot after scopes if present
for i=1:3
  vn = sprintf('scope%d_after', i);
  if evalin('base', sprintf('exist(''%s'',''var'')', vn))
    s = evalin('base', vn);
    fig = figure('Visible','off','Position',[50 50 1000 700]);
    if isstruct(s) && isfield(s,'signals')
      nsig = numel(s.signals);
      for k=1:nsig
        subplot(nsig,1,k);
        plot(s.time, s.signals(k).values);
        title(sprintf('after Scope%d sig%d %s', i, k, s.signals(k).label));
        grid on;
      end
    else
      plot(s);
      title(vn);
    end
    saveas(fig, fullfile(outDir, sprintf('after_scope%d.png', i)));
    close(fig);
    fprintf('saved after_scope%d.png\n', i);
  end
end
for i=1:3
  vn = sprintf('scope%d_before', i);
  % before scopes were in previous model session - may not exist now
  if evalin('base', sprintf('exist(''%s'',''var'')', vn))
    s = evalin('base', vn);
    fig = figure('Visible','off','Position',[50 50 1000 700]);
    if isstruct(s) && isfield(s,'signals')
      nsig = numel(s.signals);
      for k=1:nsig
        subplot(nsig,1,k);
        plot(s.time, s.signals(k).values);
        title(sprintf('before Scope%d sig%d %s', i, k, s.signals(k).label));
        grid on;
      end
    else
      plot(s); title(vn);
    end
    saveas(fig, fullfile(outDir, sprintf('before_scope%d.png', i)));
    close(fig);
  end
end

% Try logsout / Dataset from afterOut
if ~isempty(afterOut)
  try
    if isprop(afterOut,'logsout') || isfield(struct(afterOut),'logsout')
      logs = afterOut.get('logsout');
    else
      logs = [];
    end
  catch
    logs = [];
  end
  if isempty(logs)
    try, logs = afterOut.logsout; catch, end
  end
  if ~isempty(logs)
    fig = figure('Visible','off','Position',[50 50 1100 900]);
    n = logs.numElements;
    for k=1:min(n,6)
      el = logs{k};
      subplot(min(n,6),1,k);
      try
        plot(el.Values.Time, el.Values.Data);
        title(el.Name); grid on;
      catch
      end
    end
    saveas(fig, fullfile(outDir,'after_logsout.png'));
    close(fig);
    fprintf('saved after_logsout.png elements=%d\n', n);
  end
end

save_system('speedloop');
saveChanges(dd);
bdclose('all');
close(dd);
fclose(fidLog);
fprintf('DONE\n');
