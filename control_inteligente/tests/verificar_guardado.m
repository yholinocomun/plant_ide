% Datos SINTETICOS para probar archivos y segmentacion; no acciona hardware.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'matlab'));
out=string(tempname);mkdir(out);
n=1200;seq=(0:n-1)';seq(701:end)=seq(701:end)+1;
t_us=seq*10000;dt_us=ones(n,1)*10000;
theta_deg=sin(seq/70);theta_dot_dps=cos(seq/70)/.7;
x_m=sin(seq/100)*.02;x_dot_ms=cos(seq/100)*.02;
u_ctrl=theta_deg*59.5+theta_dot_dps*1.7;d_pwm=zeros(n,1);
u_cmd=fix(u_ctrl);u_applied=sign(u_cmd).*min(abs(u_cmd)+30,255);
u_applied(abs(u_cmd)<3)=0;
setpoint_deg=zeros(n,1);control_on=zeros(n,1);control_on(51:1100)=1;
u_applied(~control_on)=0;pos_on=zeros(n,1);sat=zeros(n,1);
T=table(seq,t_us,dt_us,theta_deg,theta_dot_dps,x_m,x_dot_ms, ...
 u_ctrl,d_pwm,u_cmd,u_applied,setpoint_deg,control_on,pos_on,sat);
archivo=fullfile(out,'SINTETICO_verificacion.csv');writetable(T,archivo);
[D,figs]=guardar_toma(archivo,out);
assert(isequal(D.filas_originales,(51:700)'));
assert(max(abs(D.e+D.y))<1e-12);
assert(max(abs(D.de+T.theta_dot_dps(51:700)))<1e-12);
assert(isequal(D.u,T.u_applied(51:700)));
assert(numel(dir(fullfile(figs,'*.png')))==4);
assert(numel(dir(fullfile(figs,'*.pdf')))==4);
S=load(fullfile(out,'datos','formato_clase','SINTETICO_verificacion.mat'));
assert(height(S.registro)==n && S.calidad.muestras_perdidas==1);
assert(S.calidad.segmentos_activos==2);
assert(S.t(1)==0 && abs(S.ei(end)-trapz(S.t,S.e))<1e-12);
fprintf('PASS: conservacion de crudos, segmento sin huecos, unidades y 8 figuras.\nQA: %s\n',out);
