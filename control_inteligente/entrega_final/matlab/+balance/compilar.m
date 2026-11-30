function compilar(base,carpeta,nombre,maxPaginas)
% Dos pasadas fijan numeración y referencias. Publicar sólo un PDF verificado.
destino=fullfile(fileparts(base),carpeta); anterior=pwd;
volver=onCleanup(@()cd(anterior)); cd(destino);
trabajo=fullfile(base,'resultados','latex',carpeta); if ~isfolder(trabajo), mkdir(trabajo); end
orden=sprintf('pdflatex -interaction=nonstopmode -halt-on-error -output-directory="%s" "%s.tex"',trabajo,nombre);
for k=1:2
    [estado,msg]=system(orden);
    if estado~=0, error('balance:Latex','%s',msg(max(1,end-2800):end)); end
end
log=fileread(fullfile(trabajo,[nombre '.log']));
n=regexp(log,'\((\d+) pages?,','tokens');
assert(~isempty(n) && str2double(n{end}{1})<=maxPaginas,'Revisar extensión del documento.');
assert(~contains(log,'There were undefined references') && ~contains(log,'There were undefined citations'), ...
    'Quedan referencias o citas pendientes.');
copyfile(fullfile(trabajo,[nombre '.pdf']),destino);
end
