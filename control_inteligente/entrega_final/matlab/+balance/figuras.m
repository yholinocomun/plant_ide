function figuras(base,S,C,corridas,M)
% PDF vectorial para LaTeX; PNG a 300 ppp para otros usos.
azul=[.04 .30 .50]; naranja=[.74 .29 .08];
f=lienzo(15,10); tiledlayout(3,1,'TileSpacing','compact','Padding','compact');
nexttile; plot(S.t,S.y,'Color',azul); ylabel('Ángulo (°)'); grid on;
nexttile; plot(S.t,S.u,'Color',naranja); ylabel('PWM aplicado'); grid on;
nexttile; plot(S.t,100*(S.x-S.x(1)),'Color',azul); ylabel('Avance (cm)'); xlabel('Tiempo (s)'); grid on;
guardar(f,base,'toma_datos','registro_lqr');
f=lienzo(13,8); scatter(S.e,S.de,5,S.u,'filled'); grid on; colormap(parula);
xlabel('Error (°)'); ylabel('Derivada del error (°/s)'); cb=colorbar; cb.Label.String='PWM aplicado';
guardar(f,base,'toma_datos','cobertura');
for j=1:5
    f=lienzo(14,8); imagesc(C.e,C.de,double(C.tablas(:,:,j))'/16);
    axis xy; colormap(turbo); clim([-255 255]); cb=colorbar; cb.Label.String='Mando (PWM)';
    xlabel('Error (°)'); ylabel('Derivada del error (°/s)');
    guardar(f,base,'controlador_'+C.carpetas(j),'ley');
    T=corridas{j,1};
    f=lienzo(13,8); tiledlayout(2,1,'TileSpacing','compact','Padding','compact');
    nexttile; plot(T.t_s,T.angulo_deg,'Color',azul,'LineWidth',1.3); grid on; ylabel('Ángulo (°)');
    nexttile; stairs(T.t_s,T.aplicado_PWM,'Color',naranja); grid on; ylabel('PWM aplicado'); xlabel('Tiempo (s)');
    guardar(f,base,'controlador_'+C.carpetas(j),'respuesta');
end
f=lienzo(15,8); hold on; estilos={'-','--','-.',':','-'};
for j=1:5
    T=corridas{j,2};
    plot(T.t_s,T.angulo_deg,estilos{j},'LineWidth',1.5,'DisplayName',C.nombres(j));
end
xlim([0 1.7]); grid on; ylabel('Ángulo (°)'); xlabel('Tiempo (s)');
legend('Location','northeast','FontSize',9); guardar(f,base,'comparacion','pulso');
f=lienzo(15,8);
iae=reshape(M.IAE_deg_s,4,5)';
bar(iae); xticks(1:5); xticklabels(C.nombres); grid on;
ylabel('IAE (°·s)'); legend('Nominal','Pulso','Motor al 80 %','Ruido','Location','northoutside','NumColumns',2);
guardar(f,base,'comparacion','robustez');
end

function f=lienzo(ancho,alto)
f=figure('Visible','off','Color','w','Units','centimeters','Position',[2 2 ancho alto]);
set(f,'DefaultAxesFontName','Arial','DefaultAxesFontSize',10,'DefaultAxesBox','off', ...
    'DefaultAxesColor','w','DefaultAxesXColor',[.12 .12 .12],'DefaultAxesYColor',[.12 .12 .12]);
if isprop(f,'Theme'), f.Theme='light'; end
end

function guardar(f,base,grupo,nombre)
cierre=onCleanup(@()close(f));
carpeta=fullfile(base,'imagenes',"img_"+grupo);
if ~isfolder(carpeta), mkdir(carpeta); end
pdf=fullfile(carpeta,nombre+".pdf");
exportgraphics(f,pdf,'ContentType','vector','BackgroundColor','white');
exportgraphics(f,fullfile(carpeta,nombre+".png"),'Resolution',300,'BackgroundColor','white');
for doc=["informe_final","slides"]
    destino=fullfile(fileparts(base),doc,'imagenes',"img_"+grupo);
    if ~isfolder(destino), mkdir(destino); end
    copyfile(pdf,destino);
end
end
