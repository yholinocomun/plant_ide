function exportar_placa(base,C)
% La primera dimensión en MATLAB es e. En C se almacena [técnica][de][e].
fid=fopen(fullfile(base,'hardware','control_final','leyes.h'),'w');
assert(fid>=0); cierre=onCleanup(@()fclose(fid));
fprintf(fid,'// Generado por MATLAB. PWM en punto fijo Q4.\n#pragma once\n#include <stdint.h>\n');
fprintf(fid,'static const uint32_t FIRMA=0x%08x;\n',balance.firma(C));
fprintf(fid,'static const int16_t ley[5][81][81]={\n');
for j=1:5
    fprintf(fid,'{\n');
    for v=1:numel(C.de)
        fprintf(fid,'{'); fprintf(fid,'%d,',C.tablas(:,v,j)); fprintf(fid,'},\n');
    end
    fprintf(fid,'},\n');
end
fprintf(fid,'};\n');
end
