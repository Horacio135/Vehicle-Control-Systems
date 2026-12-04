function carpeta=runHistoricalScenario(identificador,carpeta)
% Restaura una instantánea de código limpio desde Git y ejecuta su entrada.
% No copia paquetes antiguos en la estructura publicada ni mezcla sus rutas.
raiz=fileparts(fileparts(fileparts(mfilename('fullpath'))));
registro=jsondecode(fileread(fullfile(raiz,'PROJECT','Development','Controllers','Validation','recorded_scenarios.json')));
assert(isfield(registro.scenarios,identificador),'Escenario histórico desconocido.');
assert(~isempty(regexp(registro.source_ref,'^[a-f0-9]{40}$','once')));
if nargin<2,carpeta=tempname;end
assert(~contains(carpeta,'"'),'La ruta no puede contener comillas.');
if ~isfolder(carpeta),mkdir(carpeta);end
paquete=fullfile(carpeta,'source_snapshot.zip');
rutas=cellfun(@(s)['"' s '"'],registro.restore_paths,'UniformOutput',false);
orden=sprintf('git -C "%s" archive --format=zip --output="%s" %s %s', ...
 raiz,paquete,registro.source_ref,strjoin(rutas,' '));
[estado,mensaje]=system(orden);assert(estado==0,'No se pudo restaurar el historial: %s',mensaje);
unzip(paquete,carpeta);
entrada=fullfile(carpeta,registro.scenarios.(identificador));assert(isfile(entrada));
rutaAnterior=path;directorioAnterior=pwd;
restaurar=onCleanup(@()restaurarEntorno(rutaAnterior,directorioAnterior)); %#ok<NASGU>
ejecutarAislado(entrada);
fprintf('Instantánea y resultados locales: %s\n',carpeta);
end
function ejecutarAislado(entrada)
run(entrada);
end
function restaurarEntorno(ruta,directorio)
path(ruta);cd(directorio);
end
