function resumen=auditar_historicos()
% Inspeccion de archivos previos; NO valida su procedencia experimental.
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
files=dir(fullfile(root,'balancin','proyecto','resultados','*.csv'));
out=fullfile(root,'control_inteligente','resultados','auditoria_historica');if ~isfolder(out),mkdir(out);end
R=cell(numel(files),7);
for k=1:numel(files)
 T=readtable(fullfile(files(k).folder,files(k).name));
 dt=diff(T.t_ms)/1000;
 R(k,:)={files(k).name,height(T),(T.t_ms(end)-T.t_ms(1))/1000,median(dt),max(dt),sqrt(mean(T.theta_deg.^2)),mean(abs(T.u_pwm)>=255)};
end
resumen=cell2table(R,'VariableNames',{'archivo','muestras','duracion_s','Ts_mediana_s','dt_max_s','RMS_theta_deg','fraccion_mando_255'});
writetable(resumen,fullfile(out,'resumen.csv'));
f=figure('Visible','off');bar(categorical(erase(string(resumen.archivo),'.csv')),resumen.RMS_theta_deg);ylabel('RMS angular (deg)');title('Archivos historicos: auditoria, no comparacion controlada');xtickangle(45);grid on;
exportgraphics(f,fullfile(out,'01_rms_historico.png'),'Resolution',180);close(f);disp(resumen);
end
