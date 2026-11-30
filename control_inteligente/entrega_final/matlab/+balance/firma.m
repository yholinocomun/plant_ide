function valor=firma(C)
% Detectar si el firmware cargado contiene los mismos cinco mapas.
crc=java.util.zip.CRC32;
crc.update(typecast(C.tablas(:),'int8'));
valor=uint32(crc.getValue());
end
