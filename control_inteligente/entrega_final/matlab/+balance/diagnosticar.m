function [S,D] = diagnosticar(base)
% Contrastar la captura original, el MAT y el CSV de clase.
id = 'lqr_lazo_cerrado_20261129_203214_042';
clase = fullfile(base,'datos','formato_clase');
S = load(fullfile(clase,[id '.mat']));
T = readtable(fullfile(clase,[id '_clase.csv']));
R = readtable(fullfile(base,'datos','crudos',[id '.csv']));
for n = string(T.Properties.VariableNames)
    assert(max(abs(S.(n)(:)-T.(n)))<1e-8,'Diferencia en %s',n);
end
assert(isequal(R,S.registro) && all(R.control_on==1) && all(R.pos_on==0));
assert(all(diff(R.seq)==1) && all(diff(R.t_us)>0));
assert(max(abs(S.t-(R.t_us-R.t_us(1))*1e-6))<1e-8);
assert(max(abs(S.y-R.theta_deg))<1e-7 && all(S.e==S.r-S.y));
assert(all(S.de==-R.theta_dot_dps) && all(S.u==R.u_applied));
residuo = S.u_controlador - (59.5*S.e+1.7*S.de);
assert(max(abs(residuo))<0.02,'El signo difiere del firmware de captura.');
D = table(height(R),S.t(end),1000*min(diff(S.t)),1000*median(diff(S.t)), ...
    1000*max(diff(S.t)),rms(S.e),min(S.e),max(S.e),max(abs(S.de)), ...
    S.x(end)-S.x(1),range(S.x),max(abs(S.u)),100*mean(R.sat), ...
    nnz(R.d_pwm),max(abs(residuo)), ...
    'VariableNames',{'N','duracion_s','dt_min_ms','dt_med_ms','dt_max_ms', ...
    'RMS_deg','e_min_deg','e_max_deg','de_max_dps','deriva_m','recorrido_m', ...
    'pico_PWM','saturacion_pct','muestras_excitadas','residuo_ley_PWM'});
end
