bdclose('all'); Simulink.data.dictionary.closeAll;
mdlDir='D:\100W\MY_PRO\MIMI-FOC\模型\SpeedLoop_Model_2021b';
cd(mdlDir);
load_system('speedloop');
dd=Simulink.data.dictionary.open(fullfile(mdlDir,'speedloop.sldd'));
sec=getSection(dd,'Design Data');
pmsm='speedloop/Surface Mount PMSM1';
eL=find(sec,'Name','L'); pL=getValue(eL); fprintf('L %g -> 0.00086\n',pL.Value); pL.Value=single(0.00086); setValue(eL,pL);
fprintf('Ldq %s -> ',get_param(pmsm,'Ldq')); set_param(pmsm,'Ldq','[0.00086 0.00086]'); fprintf('%s\n',get_param(pmsm,'Ldq'));
fprintf('KConstText %s -> ',get_param(pmsm,'KConstText'));
set_param(pmsm,'KConstText','Permanent flux linkage constant (lambda_pm):');
eF=find(sec,'Name','flux');
if isempty(eF)
  fp=Simulink.Parameter(single(0.0035)); fp.DataType='single'; addEntry(sec,'flux',fp); fprintf('add flux\n');
else
  pF=getValue(eF); if isa(pF,'Simulink.Parameter'); pF.Value=single(0.0035); setValue(eF,pF); else setValue(eF,single(0.0035)); end; fprintf('set flux\n');
end
set_param(pmsm,'KConst','lambda_pm'); set_param(pmsm,'lambda_pm','flux');
fprintf('%s calc=%s\n',get_param(pmsm,'KConstText'),get_param(pmsm,'lambda_pm_calc'));
set_param('speedloop/FOC_Model/currloop/If Action Subsystem1/Constant2','Value','0.5');
set_param('speedloop/FOC_Model/currloop/If Action Subsystem3/Constant1','Value','0.5');
eKp=find(sec,'Name','spd_kp'); eKi=find(sec,'Name','spd_ki');
pKp=getValue(eKp); pKi=getValue(eKi);
fprintf('spd_kp %g->0.00104 spd_ki %g->0.00832\n',pKp.Value,pKi.Value);
pKp.Value=single(0.00104); pKi.Value=single(0.00832); setValue(eKp,pKp); setValue(eKi,pKi);
save_system('speedloop'); saveChanges(dd);
fprintf('SAVED\n');
bdclose('all'); Simulink.data.dictionary.closeAll;