%% Generate ERT C code for FOC_Model subsystem, then copy into user/foc
mdlDir = fileparts(mfilename('fullpath'));
cd(mdlDir);
userFoc = fullfile(fileparts(fileparts(mdlDir)), 'user', 'foc');

conflictNames = {'L','Rs','Pn','Udc','Ke','J','B','Flux','flux', ...
    'spd_kp','spd_ki','curr_d_kp','curr_d_ki','curr_q_kp','curr_q_ki','CurrKp','CurrKi'};
for k = 1:numel(conflictNames)
    if evalin('base', sprintf('exist(''%s'',''var'')', conflictNames{k}))
        evalin('base', sprintf('clear %s', conflictNames{k}));
    end
end

load_system('speedloop');
set_param('speedloop', 'GenerateReport', 'off');
set_param('speedloop', 'LaunchReport', 'off');
set_param('speedloop', 'GenCodeOnly', 'on');
set_param('speedloop', 'GenerateMakefile', 'off');

% Drop leftover probes
cl = 'speedloop/FOC_Model/currloop';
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

fprintf('=== rtwbuild FOC_Model start ===\n');
rtwbuild('speedloop/FOC_Model');
fprintf('=== rtwbuild FOC_Model done ===\n');

srcDir = fullfile(mdlDir, 'FOC_Model_ert_rtw');
if ~exist(srcDir, 'dir')
    error('Generated folder missing: %s', srcDir);
end
d = dir(srcDir);
fprintf('Generated files:\n');
for i = 1:numel(d)
    if ~d(i).isdir
        fprintf('  %s  %d\n', d(i).name, d(i).bytes);
    end
end

% Backup current user copies
ts = datestr(now, 'yyyymmdd_HHMMSS');
bakDir = fullfile(userFoc, ['bak_before_regen_' ts]);
if ~exist(bakDir, 'dir'), mkdir(bakDir); end
for f = {'FOC_Model.c','FOC_Model.h','rtwtypes.h'}
    src = fullfile(userFoc, f{1});
    if exist(src, 'file')
        copyfile(src, fullfile(bakDir, f{1}));
    end
end
fprintf('Backup -> %s\n', bakDir);

% Transplant generated sources (not ert_main.c)
copyfile(fullfile(srcDir, 'FOC_Model.c'), fullfile(userFoc, 'FOC_Model.c'));
copyfile(fullfile(srcDir, 'FOC_Model.h'), fullfile(userFoc, 'FOC_Model.h'));
if exist(fullfile(srcDir, 'rtwtypes.h'), 'file')
    copyfile(fullfile(srcDir, 'rtwtypes.h'), fullfile(userFoc, 'rtwtypes.h'));
end
fprintf('Copied FOC_Model.c/h + rtwtypes.h into %s\n', userFoc);

% Print Chart / key params from generated C for sanity
txt = fileread(fullfile(userFoc, 'FOC_Model.c'));
toks = regexp(txt, 'temporalCounter_i1 >= (\d+)', 'tokens');
fprintf('Generated Chart thresholds:\n');
for i = 1:numel(toks)
    fprintf('  >= %s\n', toks{i}{1});
end
if contains(txt, '0.2831')
    fprintf('WARN: still contains 0.2831 IC\n');
else
    fprintf('OK: no 0.2831 IC in generated C\n');
end
