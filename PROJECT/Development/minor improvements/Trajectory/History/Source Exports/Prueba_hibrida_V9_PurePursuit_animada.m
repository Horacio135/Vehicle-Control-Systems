% Fuente histórica reconstruida desde la base compartida y sus aportaciones.
carpetaHistorica=fileparts(mfilename('fullpath'));
addpath(fullfile(carpetaHistorica,'../../../../../Tools'));
archivoHistorico=reconstruirFuenteHistorica(fullfile(carpetaHistorica,'Prueba_hibrida_V9_PurePursuit_animada.recipe.json'),fileparts(carpetaHistorica));
run(archivoHistorico);
