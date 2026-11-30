% Referencia seleccionada: ESC dirección, Q reducida, R=[1 1].^2.
carpeta=fileparts(mfilename('fullpath'));addpath(carpeta,'-begin');
[resumen,archivo]=simularCircuito14(struct());
disp(resumen);fprintf('Resultado guardado en %s\n',archivo);
