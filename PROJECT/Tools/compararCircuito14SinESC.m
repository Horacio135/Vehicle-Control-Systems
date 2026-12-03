function compararCircuito14SinESC
% Comparación solicitada: cambia ESC y la presencia de sensores/estimador.
actual=restaurarLazoReferencia14;
rutaAnterior=path;restaurar=onCleanup(@()path(rutaAnterior)); %#ok<NASGU>
salida=fullfile(fileparts(mfilename('fullpath')),'..','Current State','Resultados','Comparacion_sin_ESC_20261201');
if ~isfolder(salida),mkdir(salida);end
addpath(actual,'-begin');
op=struct('ABS',true,'TC',true,'ESC',false,'usarSensoresEstimador',false,...
 'salida',fullfile(salida,'Sin_ESC_estado_directo'));
[r1,a1]=simularCircuito14(op);
[r2,a2]=simularCircuito14(struct('salida',fullfile(salida,'Estado_actual_completo')));
assert(~any(loadHist(a1).ESC));
assert(strcmp(r2.finalizacion,'Vuelta completada')&&abs(r2.tiempo_s-47.168)<.0021);
fid=fopen(fullfile(salida,'Comparacion.json'),'w','n','UTF-8');
fprintf(fid,'%s',jsonencode(struct('sin_ESC_directo',r1,'estado_actual',r2,...
 'nota','Cambian simultáneamente ESC y sensores/estimador: no aísla el efecto del ESC.'),PrettyPrint=true));fclose(fid);
renderizar(a1,a2,fullfile(salida,'Comparacion_14_sin_ESC_directo_vs_estado_actual_2D.mp4'));
end

function h=loadHist(a)
d=load(a,'h');h=d.h;
end

function renderizar(a1,a2,archivo)
d={load(a1),load(a2)};
fig=figure('Visible','off','Color','w','Position',[30 30 1600 950]);
limites=[min(d{1}.pista.bordeIzq(:,1))-12 max(d{1}.pista.bordeIzq(:,1))+12 ...
 min(d{1}.pista.bordeIzq(:,2))-12 max(d{1}.pista.bordeIzq(:,2))+12];
colores={[.92 .35 .06],[.05 .35 .85]};
nombres={'ABS + TC | sin ESC | estado real directo','Estado actual | ABS + TC + ESC | sensores + estimador'};
for j=1:2
 ax(j)=axes(fig,'Position',[.045+(j-1)*.49 .39 .44 .53]);hold(ax(j),'on');grid(ax(j),'on');axis(ax(j),'equal');axis(ax(j),limites);
 p=d{j}.pista;
 plot(ax(j),p.bordeIzq(:,1),p.bordeIzq(:,2),'Color',[.7 .7 .7]);plot(ax(j),p.bordeDer(:,1),p.bordeDer(:,2),'Color',[.7 .7 .7]);
 plot(ax(j),p.conoIzq(:,1),p.conoIzq(:,2),'^','Color',[.95 .55 .05],'MarkerSize',3);
 plot(ax(j),p.conoDer(:,1),p.conoDer(:,2),'^','Color',[.1 .35 .9],'MarkerSize',3);
 trazas(j)=plot(ax(j),nan,nan,'Color',colores{j},'LineWidth',1.5);
 coches(j)=patch(ax(j),nan,nan,colores{j},'EdgeColor','k');
 estimados(j)=plot(ax(j),nan,nan,':','Color',[.6 .1 .6],'LineWidth',2);
 title(ax(j),nombres{j},'FontSize',12);xlabel(ax(j),'X [m]');ylabel(ax(j),'Y [m]');
 texto(j)=annotation(fig,'textbox',[.04+(j-1)*.49 .29 .45 .09],'EdgeColor','none','FontSize',11);
end
ag=axes(fig,'Position',[.07 .075 .86 .16]);hold(ag,'on');grid(ag,'on');
for j=1:2,plot(ag,d{j}.h.t,d{j}.h.z(:,4),'Color',colores{j},'LineWidth',1.3);end
xlabel(ag,'Tiempo [s]');ylabel(ag,'Velocidad longitudinal [m/s]');legend(ag,{'Sin ESC, estado directo','Estado actual completo'},'Location','best');
cursor=xline(ag,0,'k:');
cabecera=annotation(fig,'textbox',[.04 .94 .92 .045],'EdgeColor','none','FontWeight','bold','FontSize',15,'HorizontalAlignment','center');
annotation(fig,'textbox',[.05 .005 .9 .035],'EdgeColor','none','FontSize',10,'String','Mismo circuito, dinámica y control nominal. Cambian ESC y sensores/estimador: esta comparación no aísla el efecto del ESC. Contorno morado: estimación.');
fps=20;fin=max(d{1}.h.t(end),d{2}.h.t(end));
tiempos=unique([0:1/fps:fin fin]);forma=[1.05 -.7;1.05 .7;-1.05 .7;-1.05 -.7;1.05 -.7];
v=VideoWriter(archivo,'MPEG-4');v.FrameRate=fps;v.Quality=90;open(v);
try
for i=1:numel(tiempos)
 t=tiempos(i);cabecera.String=sprintf('Circuito de 14 curvas | comparación sincronizada | t = %.2f s | x1',t);cursor.Value=t;
 for j=1:2
  h=d{j}.h;k=min(numel(h.t),floor(t/d{j}.p.dt)+1);z=h.z(k,:);
  rot=[cos(z(3)) -sin(z(3));sin(z(3)) cos(z(3))];xy=forma*rot'+z(1:2);
  set(coches(j),'XData',xy(:,1),'YData',xy(:,2));ids=unique([1:10:k k]);set(trazas(j),'XData',h.z(ids,1),'YData',h.z(ids,2));
  if j==2,e=h.estimado(k,:);rot=[cos(e(3)) -sin(e(3));sin(e(3)) cos(e(3))];xy=forma*rot'+e(1:2);set(estimados(j),'XData',xy(:,1),'YData',xy(:,2));end
  estado='En curso';if t>=h.t(end),estado=h.motivo;end
  texto(j).String=sprintf('v = %.2f m/s | avance %.1f %% | error lateral %+.3f m\nABS %d | TC %d | ESC %d | %s',z(4),100*h.avance(k)/d{j}.pista.longitud,h.error(k),h.ABS(k),h.TC(k),h.ESC(k),estado);
 end
 drawnow;f=getframe(fig);writeVideo(v,f);
 if i==min(500,numel(tiempos)),imwrite(f.cdata,fullfile(fileparts(archivo),'Previa.png'));end
 if mod(i,300)==0,fprintf('Render comparativo: %d / %d\n',i,numel(tiempos));end
end
close(v);close(fig);
catch fallo,close(v);close(fig);rethrow(fallo);end
lector=VideoReader(archivo);assert(abs(lector.Duration-fin)<.15);
for fr=[0 .5 .99],lector.CurrentTime=fr*(lector.Duration-1/fps);assert(~isempty(readFrame(lector)));end
fprintf('VIDEO VERIFICADO: %s | %.3f s | %g fps\n',archivo,lector.Duration,lector.FrameRate);
end
