function tabla=comparar_reales(base,C)
% Comparar los primeros cuatro segundos sin pérdidas de cada ensayo activo.
% Conservar también el motivo si el ensayo no admite comparación.
archivos=dir(fullfile(base,'datos','ensayos_reales','modo*.csv'));
nombres={'captura','tecnica','estado','RMS_real_deg','RMS_sim_deg','RMSE_sim_real_deg', ...
    'RMS_PWM_real','RMS_PWM_sim','dt_max_ms','inferencia_max_us','sat_real_pct'};
tabla=table('Size',[0 numel(nombres)],'VariableTypes', ...
    [{'string','string','string'},repmat({'double'},1,8)],'VariableNames',nombres);
for f=archivos'
    T=readtable(fullfile(f.folder,f.name)); fila={string(f.name),"","incompleto",NaN,NaN,NaN,NaN,NaN,NaN,NaN,NaN};
    eventos=fullfile(f.folder,replace(f.name,'.csv','_eventos.txt'));
    if ~isfile(eventos) || ~contains(fileread(eventos),sprintf('# BALANCE_FINAL_V1 %08x',balance.firma(C)))
        fila{3}="firma distinta"; tabla(end+1,:)=fila; continue;
    end
    k=find(T.control_on==1,1);
    if isempty(k) || height(T)<k+400, tabla(end+1,:)=fila; continue; end
    R=T(k:k+400,:); j=R.modo(1);
    if any(diff(R.seq)~=1 | diff(R.t_us)<=0 | diff(R.t_us)>12000) || ...
            ~ismember(j,1:5) || any(R.modo~=j | R.control_on~=1) || any(~isfinite(R{:,:}),'all')
        fila{3}="segmento discontinuo"; tabla(end+1,:)=fila; continue;
    end
    t=(R.t_us-R.t_us(1))*1e-6; inicial=[R.x_m(1);R.x_dot_ms(1);deg2rad(R.theta_deg(1));deg2rad(R.theta_dot_dps(1))];
    sim=balance.simular(C,j,"nominal",inicial,ceil(t(end)*100)/100);
    y=interp1(sim.t_s,sim.angulo_deg,t); pwm=interp1(sim.t_s,sim.aplicado_PWM,t,'previous');
    tabla(end+1,:)={string(f.name),C.nombres(j),"comparado",rms(R.theta_deg),rms(y), ...
        rms(y-R.theta_deg),rms(R.u_applied),rms(pwm),max(R.dt_us)/1000,max(R.inferencia_us),100*mean(R.sat)};
end
writetable(tabla,fullfile(base,'resultados','comparacion_real.csv'));
end
