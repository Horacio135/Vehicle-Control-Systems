function carpeta=restaurarLazoReferencia14
% Recupera el lazo publicado anterior a la reorganización portable.
raiz=fileparts(fileparts(fileparts(mfilename('fullpath'))));
revision='56c1c752950ceb414cd42f2c798f8dbec8c28c5f';
carpetaBase=tempname;mkdir(carpetaBase);paquete=fullfile(carpetaBase,'fuentes.zip');
orden=sprintf('git -C "%s" archive --format=zip --output="%s" %s "PROJECT/Current State"',raiz,paquete,revision);
[estado,mensaje]=system(orden);assert(estado==0,'No se pudo recuperar el lazo de referencia: %s. Se necesita el historial Git completo.',mensaje);
unzip(paquete,carpetaBase);carpeta=fullfile(carpetaBase,'PROJECT','Current State');
end
