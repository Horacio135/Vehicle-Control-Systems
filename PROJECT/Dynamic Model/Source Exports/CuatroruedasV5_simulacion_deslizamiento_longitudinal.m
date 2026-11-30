% Versión histórica: base P2 común y aportaciones propias separadas.
carpetaHistorica=fileparts(mfilename('fullpath'));
addpath(fullfile(carpetaHistorica,'../../Tools'));
archivoHistorico=reconstruirFuenteHistorica(fullfile(carpetaHistorica,'CuatroruedasV5_simulacion_deslizamiento_longitudinal.recipe.json'),fileparts(carpetaHistorica));
run(archivoHistorico);
