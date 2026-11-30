function ejecutar(base)
% Ejecutar desde main.m; el estado y los archivos se resuelven localmente.
previo=rng; restaurar=onCleanup(@()rng(previo)); rng(5307,'twister');
salida=fullfile(base,'resultados');
if ~isfolder(salida), mkdir(salida); end
%% Datos reales y entrenamiento local
[S,D]=balance.diagnosticar(base);
writetable(D,fullfile(salida,'diagnostico_lqr.csv'));
A=balance.aprender(S); C=balance.disenar(A);
writeFIS(A.fis,fullfile(salida,'control_anfis.fis'));
balance.exportar_placa(base,C);
q=A.indicePrueba;
for j=[3 4]
    F=griddedInterpolant({C.e,C.de},double(C.tablas(:,:,j))/16,'linear','nearest');
    pred=F(S.e(q),S.de(q)); A.rmseMando(j-2)=rms(pred-S.u_controlador(q));
end
local=table(["MLP mando";"ANFIS mando";"NARX 1 paso";"Persistencia 1 paso";"NARX 10 pasos";"Persistencia 10 pasos"], ...
    [A.rmseMando(:); A.rmseNarx; A.rmsePersist; A.rmse10; A.persist10], ...
    ["PWM";"PWM";"grados";"grados";"grados";"grados"],'VariableNames',{'metodo','RMSE','unidad'});
local(end+1,:)={"Físico 10 pasos",A.fisico10,"grados"};
writetable(local,fullfile(salida,'prueba_temporal.csv'));
%% Comparación con los mismos escenarios en cada técnica
casos=["nominal","pulso","motor_debil","ruido"]; M=table;
corridas=cell(5,numel(casos));
for j=1:5
    carpeta=fullfile(salida,C.carpetas(j)); if ~isfolder(carpeta), mkdir(carpeta); end
    for k=1:numel(casos)
        [corridas{j,k},fila]=balance.simular(C,j,casos(k));
        M=[M;fila]; %#ok<AGROW>
        writetable(corridas{j,k},fullfile(carpeta,casos(k)+".csv"));
    end
end
assert(height(M)==20 && all(isfinite(M.IAE_deg_s)) && all(M.pico_PWM<=255));
writetable(M,fullfile(salida,'metricas_simulacion.csv'));
save(fullfile(salida,'disenos.mat'),'A','C','M','D');
disp(D); disp(M(M.escenario=="nominal",:)); disp(local);
%% Publicación y actualización de los documentos
balance.figuras(base,S,C,corridas,M);
real=balance.comparar_reales(base,C);
balance.tablas_tex(base,D,A,C,M,real);
balance.compilar(base,'informe_final','articulo',6);
balance.compilar(base,'slides','presentacion',inf);
end
