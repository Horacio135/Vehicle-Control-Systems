% Fuente histórica reconstruida desde la base compartida y sus aportaciones.
carpetaHistorica=fileparts(mfilename('fullpath'));
addpath(fullfile(carpetaHistorica,'../../../../../Tools'));
archivoHistorico=reconstruirFuenteHistorica(fullfile(carpetaHistorica,'Prueba_hibrida_V12_35ms_3D_Aceleracion_agresiva.recipe.json'),fileparts(carpetaHistorica));
run(archivoHistorico);
