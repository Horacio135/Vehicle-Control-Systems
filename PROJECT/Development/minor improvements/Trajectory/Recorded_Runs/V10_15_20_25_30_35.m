% Fuente histórica reconstruida desde la base compartida y sus aportaciones.
carpetaHistorica=fileparts(mfilename('fullpath'));
addpath(fullfile(carpetaHistorica,'../../../../Tools'));
archivoHistorico=reconstruirFuenteHistorica(fullfile(carpetaHistorica,'V10_15_20_25_30_35.recipe.json'));
run(archivoHistorico);
