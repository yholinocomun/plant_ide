function Q=revisar_piloto(archivo)
% Diagnostico SIN excitacion: no entrena ni normaliza el piloto.
T=readtable(archivo);
vars={'t_us','dt_us','seq','theta_deg','setpoint_deg','u_applied','control_on','sat','d_pwm'};
assert(all(ismember(vars,T.Properties.VariableNames)),'CSV incompatible');
assert(height(T)>1 && all(isfinite(T{:,vars}),'all'),'CSV vacio o no finito');
assert(all(diff(T.t_us)>0),'Reloj no monotono/reinicio');
active=T.control_on==1;
assert(any(active),'No hubo control activo');
edges=diff([false;active;false]);a=find(edges==1);b=find(edges==-1)-1;
Q.archivo=string(archivo);Q.segmentos_activos=numel(a);
Q.duracion_activa_max_s=max((T.t_us(b)-T.t_us(a))*1e-6);
Q.filas_perdidas=sum(max(diff(T.seq)-1,0));
Q.secuencia_invalida=any(diff(T.seq)<=0);
Q.jitter_max_activo_s=max(abs(T.dt_us(active)*1e-6-0.01));
e=T.theta_deg(active)-T.setpoint_deg(active);
Q.rms_error_deg=sqrt(mean(e.^2));Q.pico_error_deg=max(abs(e));
Q.saturacion_pct=100*mean(T.sat(active));
Q.hubo_excitacion=any(T.d_pwm(active)~=0);
Q.revisar_antes_de_excitar=Q.duracion_activa_max_s<20 || Q.filas_perdidas>0 || ...
 Q.secuencia_invalida || Q.jitter_max_activo_s>=.002 || Q.saturacion_pct>=1 || ...
 Q.pico_error_deg>=10 || Q.segmentos_activos>1 || Q.hubo_excitacion;
out=fullfile(fileparts(fileparts(mfilename('fullpath'))),'resultados','pilotos');
if ~isfolder(out),mkdir(out);end
[~,name]=fileparts(archivo);writetable(struct2table(Q),fullfile(out,string(name)+"_calidad.csv"));
f=figure('Visible','off');t=(T.t_us-T.t_us(1))*1e-6;
tiledlayout(3,1);nexttile;plot(t,T.theta_deg-T.setpoint_deg);ylabel('Error (deg)');grid on;
nexttile;plot(t,T.u_applied);ylabel('PWM aplicado');grid on;
nexttile;stairs(t,T.control_on);ylabel('Control activo');xlabel('Tiempo (s)');ylim([-.1 1.1]);grid on;
exportgraphics(f,fullfile(out,string(name)+"_piloto.png"),'Resolution',180);close(f);disp(Q);
fprintf('Estos indicadores no garantizan estabilidad ni identificabilidad. Revisar deriva y video del ensayo.\n');
end
