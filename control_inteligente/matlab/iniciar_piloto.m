%% 
function [archivo,Q] = iniciar_piloto(puerto)
% Piloto LQR de 60 s. El firmware V3 activa el control autonomamente; excitacion manual.
% Uso: iniciar_piloto o iniciar_piloto("/dev/ttyACM0").
arguments
 puerto (1,1) string = ""
end
if puerto==""
 disponibles=string(serialportlist('available'));
 % En Linux, excluir UART internos ttyS del descubrimiento USB automatico.
 % Un puerto diferente sigue siendo utilizable si se pasa explicitamente.
 if isunix && ~ismac
  disponibles=disponibles(startsWith(disponibles,"/dev/ttyACM") | ...
   startsWith(disponibles,"/dev/ttyUSB"));
 end
 if isempty(disponibles)
  error('No se detecta un puerto USB del ESP32. Conecte la placa con un cable de datos y cierre el monitor serie; para otro tipo de puerto paselo explicitamente.');
 elseif numel(disponibles)>1
  disp(disponibles);
  error('Hay varios puertos. Use iniciar_piloto("puerto_del_ESP32").');
 end
 puerto=disponibles(1);
end
fprintf('Registro sin excitacion. El firmware V3 activa autonomamente el LQR.\n');
fprintf('Mantenga al menos 20 s continuos de equilibrio. No pulse Excitacion en este piloto.\n');
archivo=capturar(puerto,60,"piloto_lqr");
Q=revisar_piloto(archivo);
end
