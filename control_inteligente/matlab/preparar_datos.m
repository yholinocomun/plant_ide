function D = preparar_datos(entrenamiento,validacion,prueba,destino)
% Tres corridas independientes. Escalador ajustado SOLO con entrenamiento.
arguments
 entrenamiento (1,1) string
 validacion (1,1) string
 prueba (1,1) string
 destino (1,1) string = ""
end
assert(numel(unique([entrenamiento validacion prueba]))==3,'Use tres archivos diferentes');
files=[entrenamiento validacion prueba];names={'train','val','test'};
vars={'theta_deg','theta_dot_dps','x_m','x_dot_ms','u_applied','setpoint_deg','d_pwm'};
for j=1:3
 T=readtable(files(j));
 required=[vars {'seq','t_us','dt_us','control_on','sat'}];
 assert(all(ismember(required,T.Properties.VariableNames)),'Formato incompatible: use captura_lqr');
 assert(all(isfinite(T{:,required}),'all'),'Datos no finitos');
 % Seleccionar UN segmento continuo activo; nunca concatenar reinicios.
 active=T.control_on==1;edges=diff([false;active;false]);a=find(edges==1);b=find(edges==-1)-1;
 assert(~isempty(a),'No hay control activo en %s',files(j));
 [~,k]=max(b-a+1);rows=a(k):b(k);T=T(rows,:);
 assert(height(T)>=1000,'Menos de 10 s activos; corrida insuficiente');
 assert(all(diff(T.seq)==1),'Hay perdidas o reinicios. Repetir captura; no interpolar automaticamente');
 t=(T.t_us-T.t_us(1))*1e-6;dt=diff(t);
 assert(all(dt>0),'Reloj no monotono');
 assert(max(abs(dt-0.01))<0.002,'Jitter >2 ms: revisar adquisicion');
 assert(all(abs(T.dt_us*1e-6-0.01)<0.002),'Periodo de control irregular');
 assert(max(abs(T.theta_deg-T.setpoint_deg))<=10,'Fuera de region angular');
 assert(mean(T.sat)<0.01,'Saturacion >=1%%: reducir excitacion/revisar controlador');
 assert(std(T.d_pwm)>0.1,'Falta excitacion externa; no aceptar como identificacion');
 D.(names{j}).raw=T;D.(names{j}).t=t;
 D.(names{j}).source=files(j);D.(names{j}).rows=[rows(1) rows(end)];
 D.(names{j}).jitter_max_s=max(abs(dt-0.01));
end
X=D.train.raw{:,vars};
D.scaler.mu=mean(X,1);D.scaler.sigma=std(X,0,1);
D.scaler.constant=D.scaler.sigma<1e-10;
D.scaler.sigma(D.scaler.constant)=1;D.scaler.variables=vars;
D.Ts=0.01;D.definition="Entrada PWM aplicado, salida angular en grados; y[k] antes de u[k]";
for j=1:3
 X=D.(names{j}).raw{:,vars};
 Z=(X-D.scaler.mu)./D.scaler.sigma;
 D.(names{j}).normalized=array2table(Z,'VariableNames',vars);
end
if destino=="",destino=fullfile(fileparts(fileparts(mfilename('fullpath'))),'datos','procesados');end
if ~isfolder(destino),mkdir(destino);end
save(fullfile(destino,'dataset.mat'),'D');
for j=1:3,writetable(D.(names{j}).normalized,fullfile(destino,string(names{j})+"_normalizado.csv"));end
fprintf('Dataset guardado en %s. Normalizacion z=(x-mu_train)/sigma_train, SIN recorte.\n',destino);
end
