function renderizarCircuito14(archivoDatos,archivoVideo)
% Contorno naranja punteado: misma huella del coche en la pose estimada.
salida=fileparts(archivoVideo);if isempty(salida),salida=pwd;end;if ~isfolder(salida),mkdir(salida);end
d=load(archivoDatos);h=d.h;p=d.p;pista=d.pista;
if ~isfield(h,'estimado')&&isfield(h,'estadoControl'),h.estimado=h.estadoControl;end
fig=figure('Visible','off','Color','w','Position',[20 20 1600 950],'MenuBar','none','ToolBar','none');
ax=axes(fig,'Position',[.06 .34 .90 .55]);hold(ax,'on');axis(ax,'equal');grid(ax,'on');
plot(ax,pista.bordeIzq(:,1),pista.bordeIzq(:,2),'Color',[.65 .65 .65]);
plot(ax,pista.bordeDer(:,1),pista.bordeDer(:,2),'Color',[.65 .65 .65]);
plot(ax,pista.conoIzq(:,1),pista.conoIzq(:,2),'^','MarkerSize',5,'Color',[.95 .5 .03]);
plot(ax,pista.conoDer(:,1),pista.conoDer(:,2),'^','MarkerSize',5,'Color',[.1 .35 .9]);
traza=plot(ax,nan,nan,'Color',[.1 .35 .85]);
trazaEst=plot(ax,nan,nan,':','Color',[.9 .35 .02],'LineWidth',1);
forma=[1 -.7;1 .7;-1 .7;-1 -.7;1 -.7];
coche=patch(ax,nan,nan,[.05 .35 .85],'EdgeColor',[.03 .15 .3],'LineWidth',1);
frente=plot(ax,nan,nan,'w-','LineWidth',3);
ruedas=gobjects(4,1);for j=1:4,ruedas(j)=patch(ax,nan,nan,[.08 .08 .08]);end
estimado=plot(ax,nan,nan,':','Color',[1 .3 .02],'LineWidth',3);
frenteEst=plot(ax,nan,nan,':','Color',[1 .3 .02],'LineWidth',2);
legend(ax,[coche estimado traza trazaEst],{'Vehículo real','Contorno estimado','Trayectoria real','Trayectoria estimada'},'Location','northeast','AutoUpdate','off');
xlabel(ax,'X [m]');ylabel(ax,'Y [m]');
titulo=annotation(fig,'textbox',[.02 .93 .96 .055],'EdgeColor','none','FontSize',15,'FontWeight','bold','HorizontalAlignment','center');
hud=annotation(fig,'textbox',[.04 .005 .94 .095],'EdgeColor','none','BackgroundColor','w','FontSize',12);
fps=20;factor=1;video=VideoWriter(archivoVideo,'MPEG-4');video.FrameRate=fps;video.Quality=85;open(video);
axGiro=axes(fig,'Position',[.08 .15 .85 .12]);hold(axGiro,'on');grid(axGiro,'on');
giroNominal=plot(axGiro,nan,nan,'Color',[.5 .5 .5]);
giroFinal=plot(axGiro,nan,nan,'Color',[.05 .35 .85],'LineWidth',1.2);
correccion=plot(axGiro,nan,nan,'Color',[.8 .15 .1],'LineWidth',1.2);
legend(axGiro,[giroNominal giroFinal correccion],{'Dirección nominal PP','Dirección final','Corrección ESC'},'Location','northeast','AutoUpdate','off','Orientation','horizontal');
xlabel(axGiro,'Tiempo [s]');ylabel(axGiro,'Ángulo [grados]');ylim(axGiro,[-32 32]);
tiempos=unique([0:factor/fps:h.t(end) h.t(end)]);
try
 for i=1:numel(tiempos)
  t=tiempos(i);k=min(numel(h.t),floor(t/p.dt)+1);z=h.z(k,:);e=h.estimado(k,:);
  R=[cos(z(3)) -sin(z(3));sin(z(3)) cos(z(3))];xy=forma*R'+z(1:2);
  set(coche,'XData',xy(:,1),'YData',xy(:,2));nariz=[.85 -.45;.85 .45]*R'+z(1:2);set(frente,'XData',nariz(:,1),'YData',nariz(:,2));
  dw=atan(p.L./(p.L/tan(h.delta(k))-p.yw));if abs(h.delta(k))<1e-9,dw=zeros(1,4);end
  for j=1:4
   giro=z(3);if j<=2,giro=giro+dw(j);end
   Rw=[cos(giro) -sin(giro);sin(giro) cos(giro)];centro=[p.xw(j) p.yw(j)]*R'+z(1:2);
   pol=[-.23 -.09;.23 -.09;.23 .09;-.23 .09]*Rw'+centro;set(ruedas(j),'XData',pol(:,1),'YData',pol(:,2));
   if h.fuerzas(k,j)<-1,color=[.85 .08 .08];elseif h.fuerzas(k,j)>1,color=[.05 .55 .15];else,color=[.08 .08 .08];end;set(ruedas(j),'FaceColor',color);
  end
  Re=[cos(e(3)) -sin(e(3));sin(e(3)) cos(e(3))];xy=forma*Re'+e(1:2);
  set(estimado,'XData',xy(:,1),'YData',xy(:,2));nariz=[.85 -.45;.85 .45]*Re'+e(1:2);set(frenteEst,'XData',nariz(:,1),'YData',nariz(:,2));
  ids=max(1,k-4000):10:k;set(traza,'XData',h.z(ids,1),'YData',h.z(ids,2));set(trazaEst,'XData',h.estimado(ids,1),'YData',h.estimado(ids,2));
  centro=(z(1:2)+e(1:2))/2;errorPos=norm(e(1:2)-z(1:2));escala=max(15,errorPos*.8+3);
  xlim(ax,centro(1)+[-1 1]*escala*1.6);ylim(ax,centro(2)+[-1 1]*escala);
  titulo.String=sprintf('Lazo 14 curvas: dirección ESC + freno selectivo | t = %.2f s | x1',t);
  estado='Simulación en curso';if i==numel(tiempos),estado=h.motivo;end
  hud.String=sprintf('Velocidad %.1f m/s | avance %.1f %% | error lateral %+.2f m | error de posición estimada %.3f m\nABS %d | TC %d | ESC dirección %d | ESC freno %d | corrección %+.2f grados | %s\nAzul: real. Naranja punteado: estimado. Ruedas rojas: demanda de freno; verdes: tracción. Reproducción de los datos guardados; las matrices Q y R son las contenidas en el MAT.', ...
   z(4),100*h.avance(k)/pista.longitud,h.error(k),errorPos,h.ABS(k),h.TC(k),h.ESC_direccion(k),h.ESC_freno(k),rad2deg(h.delta_ESC(k)),estado);
  idsGiro=max(1,k-4000):5:k;
  set(giroNominal,'XData',h.t(idsGiro),'YData',rad2deg(h.delta_nominal(idsGiro)));
  set(giroFinal,'XData',h.t(idsGiro),'YData',rad2deg(h.delta(idsGiro)));
  set(correccion,'XData',h.t(idsGiro),'YData',rad2deg(h.delta_ESC(idsGiro)));
  xlim(axGiro,[max(0,t-8) max(8,t)]);
  drawnow;frame=getframe(fig);writeVideo(video,frame);
  if i==min(241,numel(tiempos)),imwrite(frame.cdata,fullfile(salida,'Previa_ESC_R07_2D.png'));end
  if mod(i,400)==0,fprintf('Render lazo completo: %d/%d\n',i,numel(tiempos));end
 end
 close(video);close(fig);
catch fallo
 close(video);if isgraphics(fig),close(fig);end;rethrow(fallo);
end
r=VideoReader(archivoVideo);
assert(abs(r.Duration-h.t(end)/factor)<.2);for f=[0 .5 .99],r.CurrentTime=f*(r.Duration-1/r.FrameRate);assert(~isempty(readFrame(r)));end
fprintf('Vídeo verificado: %.3f s, %.0f fps; %s\n',r.Duration,r.FrameRate,h.motivo);
end
