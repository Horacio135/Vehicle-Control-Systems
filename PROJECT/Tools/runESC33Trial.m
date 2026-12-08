function [resumen,archivo]=runESC33Trial(version,qSigma,rSigma,salida,semilla,tiempoMaximo)
% Reproduce las campañas de 33 curvas con el núcleo portable publicado.
% version: 'selective', 'motor_cut' o 'V3'. No modifica Current State.
% qSigma: [X Y psi vx vy] antes del cuadrado; rSigma: [GPS_X GPS_Y].
% Para ensayos cortos de montaje, indicar tiempoMaximo; por defecto 600 s.
if nargin<5,semilla=1;end
if nargin<6,tiempoMaximo=600;end
validateattributes(qSigma,{'numeric'},{'real','finite','nonnegative','numel',5});
validateattributes(rSigma,{'numeric'},{'real','finite','positive','numel',2});
validateattributes(tiempoMaximo,{'numeric'},{'real','finite','positive','scalar'});
assert(ismember(string(version),["selective","motor_cut","V3"]),'Versión desconocida.');
trialRepo=fileparts(fileparts(fileparts(mfilename('fullpath'))));
trialCore=fullfile(trialRepo,'PROJECT','Current State');
trialSources=fullfile(trialRepo,'PROJECT','Development','Controllers','ESC');
trialRuntime=tempname;assert(startsWith(trialRuntime,tempdir,'IgnoreCase',true));mkdir(trialRuntime);
trialPath=path;trialCleanup=onCleanup(@()restaurar(trialPath,trialRuntime)); %#ok<NASGU>
copyfile(fullfile(trialCore,'*.m'),trialRuntime);
copyfile(fullfile(trialCore,'FS_Horacio.mlx'),trialRuntime);

% Las variantes historicas conservan el ESC/coordinador anteriores a la seleccion V3.
% Se requiere historial Git para reproducir 'selective' y 'motor_cut'.
if string(version)~="V3"
 revisionFija='4be71dceff196cda5599d51289e47b6e5c0743a3';
 nombresHistoricos={'controlESC.m'};
 if string(version)=="selective",nombresHistoricos{end+1}='controlador.m';end
 for j=1:numel(nombresHistoricos)
  orden=sprintf('git -C "%s" show %s:"PROJECT/Current State/%s"',trialRepo,revisionFija,nombresHistoricos{j});
  [estado,texto]=system(orden);assert(estado==0,'No se pudo restaurar la variante historica; obtenga el historial Git.');
  escribir(fullfile(trialRuntime,nombresHistoricos{j}),texto);
 end
end

if string(version)~="selective"
 texto=fileread(fullfile(trialSources,'controlador_motor_cut.m'));
 texto=strrep(texto,'function [f,delta,mem,info]=controlador_motor_cut(', ...
  'function [f,delta,mem,info]=controlador(');
 escribir(fullfile(trialRuntime,'controlador.m'),texto);
end
if string(version)=="V3"
 texto=fileread(fullfile(trialSources,'controlESC_V3.m'));
 texto=strrep(texto,'function [delta,freno,mem,info]=controlESC_V3(', ...
  'function [delta,freno,mem,info]=controlESC(');
 escribir(fullfile(trialRuntime,'controlESC.m'),texto);
end
trialData=load(fullfile(trialRepo,'PROJECT','Results','Complete Loop','Extreme_33_Corners', ...
 'Complete_Loop__Lazo_completo_33_curvas.mat'),'pista','perfil','plan');
assert(height(trialData.pista.curvas)==33&&trialData.pista.ancho==6);
trialCfg=struct('ancho',6,'velocidadMaxima',40,'tiempoMaximo',tiempoMaximo,'errorAbandono',10,'obstaculo',[]);
escenario=struct('cfg',trialCfg,'plan',trialData.plan,'pista',trialData.pista,'perfil',trialData.perfil);
escenario.opciones=struct('Q_sigma',qSigma(:).','R_sigma',rSigma(:).','semilla',semilla, ...
 'ABS',true,'TC',true,'ESC',true,'usarSensoresEstimador',true,'salida',salida,'tiempoMaximo',tiempoMaximo);
addpath(trialRuntime,'-begin');run(fullfile(trialRuntime,'FS_Horacio.mlx'));
assert(isequal(resumen.Q,diag(qSigma(:).^2))&&isequal(resumen.R,diag(rSigma(:).^2)));
end

function escribir(archivo,texto)
fid=fopen(archivo,'w','n','UTF-8');assert(fid>=0);limpieza=onCleanup(@()fclose(fid)); %#ok<NASGU>
fprintf(fid,'%s',texto);
end

function restaurar(anterior,temporal)
path(anterior);
assert(startsWith(temporal,tempdir,'IgnoreCase',true));
if isfolder(temporal),rmdir(temporal,'s');end
end
