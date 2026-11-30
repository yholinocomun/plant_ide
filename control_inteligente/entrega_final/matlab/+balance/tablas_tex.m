function tablas_tex(base,D,A,C,M,real)
% Una versión de cada tabla para ambos PDF. Las cifras provienen del MAT.
for doc=["informe_final","slides"]
    carpeta=fullfile(fileparts(base),doc,'generados'); if ~isfolder(carpeta), mkdir(carpeta); end
    fid=fopen(fullfile(carpeta,'cifras.tex'),'w','n','UTF-8'); assert(fid>=0);
    fin=onCleanup(@()fclose(fid));
    claves=["Muestras","Duracion","RmsLqr","Deriva","MinError","MaxError","MaxVel","PicoLqr","PeriodoMax", ...
        "KpPso","KdPso","RedMando","AnfisMando","NarxUno","RefUno","NarxDiez","RefDiez","FisicoDiez"];
    numeros=[D.N,D.duracion_s,D.RMS_deg,100*D.deriva_m,D.e_min_deg,D.e_max_deg,D.de_max_dps,D.pico_PWM,D.dt_max_ms, ...
        C.K,A.rmseMando,A.rmseNarx,A.rmsePersist,A.rmse10,A.persist10,A.fisico10];
    formatos=["%d","%.3f","%.3f","%.2f","%.2f","%.2f","%.1f","%.0f","%.3f", ...
        "%.2f","%.2f","%.2f","%.3f","%.3f","%.3f","%.3f","%.3f","%.3f"];
    for i=1:numel(claves)
        fprintf(fid,'\\newcommand{\\%s}{%s}\n',claves(i),sprintf(formatos(i),numeros(i)));
    end
    fprintf(fid,'\\newcommand{\\Bloques}{%d, %d y %d}\n',A.bloques);
    nominal=M(M.escenario=="nominal",:);
    [~,errorMin]=min(nominal.IAE_deg_s); [~,pwmMin]=min(nominal.RMS_PWM);
    [~,cruceMin]=min(nominal.sobrepaso_pct);
    fprintf(fid,'\\newcommand{\\TiempoRango}{%.2f y %.2f}\n',min(nominal.ts_s),max(nominal.ts_s));
    fprintf(fid,'\\newcommand{\\ComparacionNominal}{%s logra el menor IAE nominal (%.3f grados\\,s) con un sobrepaso de %.1f\\,\\%%. ', ...
        nominal.tecnica(errorMin),nominal.IAE_deg_s(errorMin),nominal.sobrepaso_pct(errorMin));
    fprintf(fid,'%s limita el sobrepaso a %.2f\\,\\%%. %s alcanza el menor esfuerzo eficaz (%.1f PWM).}\n', ...
        nominal.tecnica(cruceMin),nominal.sobrepaso_pct(cruceMin),nominal.tecnica(pwmMin),nominal.RMS_PWM(pwmMin));
    fprintf(fid,'\\newcommand{\\DerivaRango}{%.1f y %.1f}\n',min(nominal.deriva_cm),max(nominal.deriva_cm));
    for caso=["motor_debil","ruido"]
        t=M(M.escenario==caso,:); [valor,ind]=min(t.IAE_deg_s);
        if caso=="ruido", clave='Ruido'; else, clave='Motor'; end
        fprintf(fid,'\\newcommand{\\Mejor%s}{%s (%.3f grados\\,s)}\n',clave,t.tecnica(ind),valor);
    end
    if any(real.estado=="comparado")
        fprintf(fid,'\\newcommand{\\EstadoBanco}{El contraste experimental se limita a las corridas con registros verificables.}\n');
    else
        fprintf(fid,'\\newcommand{\\EstadoBanco}{La comparación física de las cinco leyes queda pendiente.}\n');
    end
    clear fin
    fid=fopen(fullfile(carpeta,'nominal.tex'),'w','n','UTF-8'); fin=onCleanup(@()fclose(fid));
    fprintf(fid,'\\begin{tabular}{lrrrr}\\toprule Técnica & $t_s$ & IAE & $M_o$ & PWM$_{\\rm rms}$\\\\\\midrule\n');
    for k=find(M.escenario=="nominal")'
        fprintf(fid,'%s & %.2f & %.3f & %.1f & %.1f \\\\\n',M.tecnica(k),M.ts_s(k),M.IAE_deg_s(k),M.sobrepaso_pct(k),M.RMS_PWM(k));
    end
    fprintf(fid,'\\bottomrule\\end{tabular}\n'); clear fin
    fid=fopen(fullfile(carpeta,'banco.tex'),'w','n','UTF-8'); fin=onCleanup(@()fclose(fid));
    ok=real(real.estado=="comparado",:);
    if isempty(ok)
        fprintf(fid,['La única evidencia física de equilibrio sostenido disponible corresponde al LQR. ' ...
            'La comparación experimental entre los cinco diseños queda pendiente de sus ensayos en el robot.']);
    else
        fprintf(fid,'Comparación emparejada durante los primeros cuatro segundos. Promedios por técnica de RMS angular en grados.\\par\\smallskip\n');
        fprintf(fid,'\\begin{tabular}{lrrr}\\toprule Técnica & Corridas & Real & Sim.\\\\\\midrule\n');
        for j=1:5
            idx=ok.tecnica==C.nombres(j);
            if any(idx)
                fprintf(fid,'%s & %d & %.3f & %.3f\\\\\n',C.nombres(j),sum(idx),mean(ok.RMS_real_deg(idx)),mean(ok.RMS_sim_deg(idx)));
            end
        end
        fprintf(fid,'\\bottomrule\\end{tabular}');
    end
    clear fin
end
end
