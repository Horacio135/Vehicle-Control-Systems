% Versión histórica: base P2 común y aportaciones propias separadas.
carpetaHistorica=fileparts(mfilename('fullpath'));
addpath(fullfile(carpetaHistorica,'../../Tools'));
archivoHistorico=reconstruirFuenteHistorica(fullfile(carpetaHistorica,'Prueba_hibrida_V8_PurePursuit_animada.recipe.json'),fileparts(carpetaHistorica));
run(archivoHistorico);
