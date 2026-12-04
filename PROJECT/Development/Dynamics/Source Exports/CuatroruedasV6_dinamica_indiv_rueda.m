% Fuente histórica reconstruida desde la base compartida y sus aportaciones.
carpetaHistorica=fileparts(mfilename('fullpath'));
addpath(fullfile(carpetaHistorica,'../../../Tools'));
archivoHistorico=reconstruirFuenteHistorica(fullfile(carpetaHistorica,'CuatroruedasV6_dinamica_indiv_rueda.recipe.json'),fileparts(carpetaHistorica));
run(archivoHistorico);
