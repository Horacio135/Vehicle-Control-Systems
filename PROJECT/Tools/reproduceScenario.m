function [resumen,archivo]=reproduceScenario(identificador,salida)
% Reproduce los casos nuevos con una implementación compartida del lazo.
raiz=fileparts(fileparts(fileparts(mfilename('fullpath'))));
if nargin<2,salida=fullfile(raiz,'PROJECT','Current State','Resultados',identificador);end
assert(~contains(identificador,{'/','\','..'}),'Identificador no válido.');
ficha=fullfile(raiz,'PROJECT','Development','Sensing and Estimation','Scenarios',[identificador '.json']);
assert(isfile(ficha),'Caso no registrado.');opciones=jsondecode(fileread(ficha));
opciones.salida=salida;
rutaAnterior=path;restaurar=onCleanup(@()path(rutaAnterior)); %#ok<NASGU>
carpeta=restaurarLazoReferencia14;addpath(carpeta,'-begin');
[resumen,archivo]=simularCircuito14(opciones);
end
