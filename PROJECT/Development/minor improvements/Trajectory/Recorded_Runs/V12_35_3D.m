% Fuente histórica reconstruida desde la base compartida y sus aportaciones.
carpetaHistorica=fileparts(mfilename('fullpath'));
addpath(fullfile(carpetaHistorica,'../../../../Tools'));
archivoHistorico=reconstruirFuenteHistorica(fullfile(carpetaHistorica,'V12_35_3D.recipe.json'));
run(archivoHistorico);
