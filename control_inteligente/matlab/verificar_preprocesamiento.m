% Pruebas con datos SINTETICOS: no son evidencia experimental.
addpath(fileparts(mfilename('fullpath')));
out=tempname;mkdir(out);n=1200;q=(0:n-1)';
for j=1:3
 seq=q;t_us=q*10000;dt_us=ones(n,1)*10000;theta_deg=sin(q/20)+j;
 theta_dot_dps=cos(q/20);x_m=q/10000;x_dot_ms=ones(n,1)*.01;
 u_ctrl=sin(q/10)*20;d_pwm=2*(2*(mod(q,20)<10)-1);u_cmd=u_ctrl+d_pwm;
 u_applied=u_cmd+30*sign(u_cmd);setpoint_deg=zeros(n,1);control_on=ones(n,1);pos_on=zeros(n,1);sat=zeros(n,1);
 T=table(seq,t_us,dt_us,theta_deg,theta_dot_dps,x_m,x_dot_ms,u_ctrl,d_pwm,u_cmd,u_applied,setpoint_deg,control_on,pos_on,sat);
 files(j)=string(fullfile(out,sprintf('sintetico_%d.csv',j)));writetable(T,files(j));
end
D=preparar_datos(files(1),files(2),files(3),fullfile(out,'processed'));
assert(max(abs(mean(D.train.normalized{:,1:5})))<1e-10);
assert(abs(mean(D.val.normalized.theta_deg))>1); % no leakage
R=D.val.normalized{:,D.scaler.variables}.*D.scaler.sigma+D.scaler.mu;
assert(max(abs(R-D.val.raw{:,D.scaler.variables}),[],'all')<1e-10);
T=readtable(files(3));T.seq(100)=T.seq(100)+1;writetable(T,files(3));
rejected=false;try,preparar_datos(files(1),files(2),files(3),out);catch err,rejected=contains(err.message,'perdidas');end
assert(rejected);disp('PASS: escalador train, inversion y rechazo de perdida');
