% Versión histórica: base P2 común y aportaciones propias separadas.
carpetaHistorica=fileparts(mfilename('fullpath'));
addpath(fullfile(carpetaHistorica,'../../Tools'));
archivoHistorico=reconstruirFuenteHistorica(fullfile(carpetaHistorica,'Prueba_hibrida_V11_35ms_3D.recipe.json'),fileparts(carpetaHistorica));
run(archivoHistorico);
