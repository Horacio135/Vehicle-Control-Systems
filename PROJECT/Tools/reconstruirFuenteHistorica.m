function archivo=reconstruirFuenteHistorica(receta,carpetaSalida)
% Reconstruye localmente una fuente histórica sin repetir la base P2 publicada.
% No necesita Python ni los documentos .mlx originales.
raiz=fileparts(fileparts(fileparts(mfilename('fullpath'))));
datos=jsondecode(fileread(receta));assert(datos.format==1);
base=leerBytes(fullfile(raiz,datos.base));
assert(strcmp(sha256(base),datos.base_sha256),'La base P2 ha cambiado.');
propios=leerBytes(fullfile(fileparts(receta),datos.additions));
operaciones=datos.operations;if isstruct(operaciones),operaciones=num2cell(operaciones);end
fragmentos=cell(numel(operaciones),1);
for i=1:numel(operaciones)
 op=operaciones{i};
 if isfield(op,'own')
  inicio=op.own(1);n=op.own(2);fragmentos{i}=propios(inicio+(1:n));
 else
  trozos=cell(2*size(op.parts,1)+1,1);
  for j=1:size(op.parts,1)
   trozos{2*j-1}=unicode2native(op.gaps{j},'UTF-8');
   inicio=op.parts(j,1);n=op.parts(j,2);trozos{2*j}=base(inicio+(1:n));
  end
  trozos{end}=unicode2native(op.gaps{end},'UTF-8');fragmentos{i}=[trozos{:}];
 end
end
codigo=[fragmentos{:}];
assert(strcmp(sha256(codigo),datos.original_sha256),'La reconstrucción no coincide con la fuente histórica.');
if nargin<2,carpetaSalida=fileparts(receta);end
if ~isfolder(carpetaSalida),mkdir(carpetaSalida);end
[~,nombre]=fileparts(receta);nombre=erase(nombre,'.recipe');
archivo=fullfile(carpetaSalida,[nombre '_local.m']);
fid=fopen(archivo,'wb');assert(fid>=0);cerrar=onCleanup(@()fclose(fid)); %#ok<NASGU>
fwrite(fid,codigo,'uint8');
end
function datos=leerBytes(archivo)
fid=fopen(archivo,'rb');assert(fid>=0);cerrar=onCleanup(@()fclose(fid)); %#ok<NASGU>
datos=fread(fid,Inf,'*uint8').';
end
function valor=sha256(datos)
motor=java.security.MessageDigest.getInstance('SHA-256');
motor.update(typecast(uint8(datos),'int8'));
valor=lower(reshape(dec2hex(typecast(motor.digest(),'uint8'),2).',1,[]));
end
