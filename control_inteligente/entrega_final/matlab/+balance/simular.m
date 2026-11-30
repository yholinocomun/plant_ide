function [T,m] = simular(C,j,caso,inicial,duracion)
% Retención de orden cero, RK4, 100 Hz. Pulso y ruido reproducibles.
if nargin<4, inicial=[0;0;deg2rad(3);0]; end
if nargin<5, duracion=4; end
caso=string(caso);
dt=.01; t=(0:dt:duracion)'; N=numel(t);
z=zeros(4,N); z(:,1)=inicial; u=zeros(N,1); uc=u; d=u;
ganancia=1; ruido=zeros(N,2);
switch caso
    case "pulso", d(t>=1 & t<1.12)=25;
    case "motor_debil", ganancia=.8;
    case "ruido"
        s=RandStream('mt19937ar','Seed',5307);
        ruido=randn(s,N,2).*[.05 1];
end
F=griddedInterpolant({C.e,C.de},double(C.tablas(:,:,j))/16,'linear','nearest');
for k=1:N
    entrada=-rad2deg(z(3:4,k))'-ruido(k,:);
    uc(k)=F(max(-6,min(6,entrada(1))),max(-80,min(80,entrada(2))));
    u(k)=balance.actuador(uc(k));
    if k==N, break; end
    f=@(estado) balance.derivada(estado,u(k)+d(k),ganancia);
    a=f(z(:,k)); b=f(z(:,k)+dt*a/2);
    c=f(z(:,k)+dt*b/2); h=f(z(:,k)+dt*c);
    z(:,k+1)=z(:,k)+dt*(a+2*b+2*c+h)/6;
end
angulo=rad2deg(z(3,:))'; T=table(t,angulo,rad2deg(z(4,:))',z(1,:)',uc,u,d, ...
    'VariableNames',{'t_s','angulo_deg','omega_dps','x_m','mando_PWM','aplicado_PWM','perturbacion_PWM'});
ultimo=find(abs(angulo)>.5,1,'last'); ts=0;
if ~isempty(ultimo)
    if ultimo==N, ts=NaN; else, ts=t(ultimo+1); end
end
m=table(C.nombres(j),caso,ts,trapz(t,abs(angulo)),rms(angulo(t>=3)), ...
    max(0,-min(angulo))/3*100,rms(u),max(abs(u)),100*mean(abs(u)==255), ...
    100*z(1,end),max(abs(angulo)), ...
    'VariableNames',{'tecnica','escenario','ts_s','IAE_deg_s','RMS_final_deg', ...
    'sobrepaso_pct','RMS_PWM','pico_PWM','sat_pct','deriva_cm','angulo_max_deg'});
end
