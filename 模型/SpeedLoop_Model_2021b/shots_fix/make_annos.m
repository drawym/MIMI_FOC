shotDir = fileparts(mfilename('fullpath'));

I = imread(fullfile(shotDir,'03_chart_sf.png'));
if size(I,3)==1, I=repmat(I,[1 1 3]); end
I = insertText(I, [16 6], '定位 Align->强拖: 原来 after(3000)=0.3s / 固件手改 30000=3s  =>  现 after(5000)=0.5s', ...
    'FontSize', 18, 'BoxColor', [180 40 40], 'BoxOpacity', 0.9, 'TextColor', 'white');
I = insertText(I, [16 size(I,1)-42], '强拖->闭环: 原来 after(17000)=1.7s  =>  现 after(22000)=2.2s (accel=20 刚好到 60rpm)', ...
    'FontSize', 18, 'BoxColor', [20 90 160], 'BoxOpacity', 0.9, 'TextColor', 'white');
imwrite(I, fullfile(shotDir,'A_chart_where.png'));

I = imread(fullfile(shotDir,'01_top.png'));
if size(I,3)==1, I=repmat(I,[1 1 3]); end
I = insertText(I, [16 6], '负载 Constant 接到 PMSM LdTrq: 原来/现在都是 0 —— 不是负载太大', ...
    'FontSize', 20, 'BoxColor', [20 120 50], 'BoxOpacity', 0.9, 'TextColor', 'white');
I = insertText(I, [16 48], '双击 Surface Mount PMSM1: mechanical 原来 [3.7e-6  0.0001  0] 粘滞偏大; 现 [3.7e-6  1e-6  0]; flux=0.0035', ...
    'FontSize', 18, 'BoxColor', [180 80 20], 'BoxOpacity', 0.9, 'TextColor', 'white');
imwrite(I, fullfile(shotDir,'A_top_load_pmsm.png'));

I = imread(fullfile(shotDir,'05_speedloop.png'));
if size(I,3)==1, I=repmat(I,[1 1 3]); end
I = insertText(I, [16 6], '双击这个 PI(z) = PID Controller3  <<< 切闭环飞车主因', ...
    'FontSize', 22, 'BoxColor', [180 30 30], 'BoxOpacity', 0.92, 'TextColor', 'white');
I = insertText(I, [16 50], '原来: 积分初值 IC=0.2831A, 限幅 +-2A     现: IC=0, 限幅 +-0.8A', ...
    'FontSize', 20, 'BoxColor', [30 30 30], 'BoxOpacity', 0.9, 'TextColor', 'yellow');
imwrite(I, fullfile(shotDir,'A_speed_pi.png'));

I = imread(fullfile(shotDir,'04_if_case3.png'));
if size(I,3)==1, I=repmat(I,[1 1 3]); end
I = insertText(I, [10 6], '路径: FOC_Model / currloop / If Action Subsystem3 (Motor_state==3 强拖)', ...
    'FontSize', 18, 'BoxColor', [180 80 20], 'BoxOpacity', 0.9, 'TextColor', 'white');
I = insertText(I, [10 46], 'iq_ref 原来 0.5A (空载偏大易抖)  =>  现 0.3A', ...
    'FontSize', 20, 'BoxColor', [20 90 160], 'BoxOpacity', 0.9, 'TextColor', 'white');
imwrite(I, fullfile(shotDir,'A_if_iq.png'));

I = imread(fullfile(shotDir,'02_currloop.png'));
if size(I,3)==1, I=repmat(I,[1 1 3]); end
I = insertText(I, [16 6], '打开 FOC_Model/currloop: 左下 Chart=时序; 中间 If Action Subsystem3=强拖电流; 左下 Constant=20 是加速度', ...
    'FontSize', 18, 'BoxColor', [40 40 40], 'BoxOpacity', 0.9, 'TextColor', 'white');
imwrite(I, fullfile(shotDir,'A_currloop.png'));

fig = figure('Visible','off','Color','w','Position',[80 80 760 440]);
axis off;
text(0.04,0.90,'速度环 PID Controller3  参数页 (双击 PI(z) 打开)','FontSize',15,'FontWeight','bold');
text(0.04,0.74,'P = spd_kp     I = spd_ki','FontSize',13);
text(0.04,0.58,'Initial condition for integrator:   0.2831  →  0','FontSize',14,'Color',[0.72 0.08 0.08],'FontWeight','bold');
text(0.04,0.44,'Upper saturation limit:             2      →  0.8','FontSize',14,'Color',[0.72 0.08 0.08],'FontWeight','bold');
text(0.04,0.30,'Lower saturation limit:            -2      → -0.8','FontSize',14,'Color',[0.72 0.08 0.08],'FontWeight','bold');
text(0.04,0.12,'空载切入时 0.2831A 积分突加就是飞车; ±2A 限幅挡不住小惯量电机','FontSize',12);
exportgraphics(fig, fullfile(shotDir,'A_pid_dialog.png'), 'Resolution', 140);
close(fig);

fprintf('annotated ok\n');
d = dir(fullfile(shotDir,'A_*.png'));
for i = 1:numel(d)
    fprintf('%s %d\n', d(i).name, d(i).bytes);
end
