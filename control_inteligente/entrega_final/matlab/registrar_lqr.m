function archivo=registrar_lqr(puerto,segundos)
% Sólo en el banco, con el firmware histórico CAPTURA_LQR_V3_AUTO.
% El LQR se arma solo en vertical y continúa funcionando al cerrar MATLAB.
if nargin<2, segundos=90; end
archivo=balance.capturar(puerto,segundos,"lqr_lazo_cerrado");
balance.guardar_toma(archivo,fileparts(mfilename('fullpath')));
end
