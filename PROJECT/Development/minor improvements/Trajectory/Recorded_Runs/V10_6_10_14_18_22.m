% Fuente histórica reconstruida desde la base compartida y sus aportaciones.
carpetaHistorica=fileparts(mfilename('fullpath'));
addpath(fullfile(carpetaHistorica,'../../../../Tools'));
archivoHistorico=reconstruirFuenteHistorica(fullfile(carpetaHistorica,'V10_6_10_14_18_22.recipe.json'));
run(archivoHistorico);
