%% Emergencia con/sin ABS: estado real directo, sin sensores ni estimador
base=fileparts(mfilename('fullpath'));
addpath(fullfile(base,'../../../Tools'),'-begin');
% Este ensayo conserva los bloques previos al núcleo portable, desde su commit.
raiz=restaurarLazoReferencia14;addpath(base,raiz,'-begin');
for sub={'Control','Dinamica','Configuracion'},addpath(fullfile(raiz,sub{1}),'-begin');end
[p,~,~]=configuracionIntegracion;
obstaculo=struct('X',80,'Y',0);trayectoria=[(0:.5:250)' zeros(501,1)];
historias=cell(1,2);resumen=struct([]);
for caso=1:2
 z=inicializarEstadoSoloTraccion([0;0;0;20;0;0],p);
 memC=[];memCap=[];u=zeros(5,1);

 N=ceil(12/p.dt);h=struct('t',zeros(N,1),'z',zeros(N,24),'estado_control',zeros(N,5), ...
  'fuerzas',zeros(N,4),'Fx',zeros(N,4),'Fy',zeros(N,4),'bloqueo',false(N,4), ...
  'emergencia',false(N,1),'ABS',false(N,1),'factorABS',nan(N,4),'distancia',zeros(N,1),'delta',zeros(N,1));
 distancia=0;activacion=NaN;detencion=NaN;detencionLong=NaN;
 for k=1:N
  dt=p.dt;if k==1,dt=0;end
  est=struct('X',z(1),'Y',z(2),'psi',z(3),'vx',z(4),'vy',z(5),'r',z(6),'ax',z(7),'ay',z(8));
  [cap,memCap]=estimarCapacidadControl(est,u,p,memCap,dt);est.zControl=adaptarEntradaControl(est,cap);
  detectado=obstaculo;if isfinite(activacion),detectado=[];end
  if caso==1
   [f,d,memC,info]=controlTotalAnterior(est,struct('v_set',20),trayectoria,detectado,p,memC,p.dt);
  else
   [f,d,memC,info]=controlTotal(est,struct('v_set',20),trayectoria,detectado,p,memC,p.dt);
  end
  if info.emergenciaActiva
   if isnan(activacion),activacion=k;end
   assert(~info.TCActivo&&strcmp(info.modo,'emergencia'));
   assert(info.ABSActivo==logical(caso==2));
   assert(d==info.deltaSolicitado);
   if caso==2
    assert(~isempty(memC.abs));h.factorABS(k,:)=info.ABS.factorAplicado;
   else,assert(max(abs(f+p.Fx_brake_max*[.3 .3 .2 .2]))<1e-10);end
   if isnan(detencionLong)&&abs(z(4))<.1,detencionLong=k;end
   if isnan(detencion)&&hypot(z(4),z(5))<.1,detencion=k;end
  else,assert(isnan(activacion),'Se ha perdido el enclavamiento');end
  [zn,tele]=pasoDinamicoSoloTraccion(z,[f(:);d],p,p.dt);
  h.t(k)=(k-1)*p.dt;h.z(k,:)=z';h.estado_control(k,:)=[est.X est.Y est.psi est.vx est.vy];
  h.fuerzas(k,:)=f;h.Fx(k,:)=tele.Fxw;h.Fy(k,:)=tele.Fyw;h.bloqueo(k,:)=logical(zn(17:20))';
  h.delta(k)=d;h.emergencia(k)=info.emergenciaActiva;h.ABS(k)=info.ABSActivo;h.distancia(k)=distancia;
  distancia=distancia+norm(zn(1:2)-z(1:2));z=zn;u=[f(:);d];
 end
 assert(isfinite(activacion));h.activacion=activacion;h.detencion=detencion;h.detencionLong=detencionLong;
 historias{caso}=h;
 r=struct('caso',caso,'ABS_en_emergencia',logical(caso==2),'activacion_s',h.t(activacion), ...
  'posicion_activacion_X_m',h.z(activacion,1),'detencion_total_s',NaN,'distancia_frenada_total_m',NaN, ...
  'detencion_longitudinal_s',h.t(detencionLong),'recorrido_hasta_detencion_longitudinal_m',h.distancia(detencionLong)-h.distancia(activacion), ...
  'X_detencion_longitudinal_m',h.z(detencionLong,1),'velocidad_lateral_final_ms',h.z(end,5), ...
  'desvio_lateral_max_m',max(abs(h.z(:,2))),'recorrido_total_12s_m',h.distancia(end), ...
  'tiempo_alguna_rueda_bloqueada_s',sum(any(h.bloqueo,2))*p.dt, ...
  'bloqueo_hasta_detencion_longitudinal_s',sum(any(h.bloqueo(activacion:detencionLong,:),2))*p.dt, ...
  'volante_solicitado_max_rad',NaN,'velocidad_lateral_max_ms',max(abs(h.z(:,5))),'guinada_max_rad_s',max(abs(h.z(:,6))));
 if isfinite(detencion),r.detencion_total_s=h.t(detencion);r.distancia_frenada_total_m=h.distancia(detencion)-h.distancia(activacion);end
 r.volante_solicitado_max_rad=max(abs(h.delta));if caso==1,resumen=r;else,resumen(caso)=r;end;disp(r);
end
a=historias{1}.activacion;b=historias{2}.activacion;assert(a==b);
assert(isequal(historias{1}.z(1:a,:),historias{2}.z(1:b,:)),'Condiciones previas distintas');
% Un canal ABS debe progresar en sus fases; no reiniciarse en cada paso.
factores=historias{2}.factorABS(a:end,:);assert(any(factores<.97,'all')&&any(factores>.81,'all'));
% La rama de emergencia conserva la memoria y llama al ABS exactamente una vez.
e=struct('X',0,'Y',0,'psi',0,'vx',20,'vy',0,'r',0,'ax',0,'ay',0);
e.zControl=[0;0;0;20;0;0;0;0;ones(8,1);zeros(4,1)];peticion=-p.Fx_brake_max*[.3 .3 .2 .2];m=[];
for j=1:10,[~,~,m]=controlABS(peticion,e.zControl,p,m,p.dt);end
[esperadas,~,mEsperada]=controlABS(peticion,e.zControl,p,m,p.dt);
mem=struct('emergencia',struct('latched',true),'abs',m);
[obtenidas,~,mem,info]=controlTotal(e,struct('v_set',20),trayectoria,[],p,mem,p.dt);
assert(isequal(obtenidas,esperadas)&&isequal(mem.abs,mEsperada)&&info.ABSActivo&&~info.TCActivo);
pSin=p;pSin.abs.habilitado=false;
[obtenidas,~,mem,info]=controlTotal(e,struct('v_set',20),trayectoria,[],pSin,mem,p.dt);
assert(isequal(obtenidas,peticion)&&~info.ABSActivo&&isempty(mem.abs));
salida=fullfile(raiz,'Resultados','Emergency_Verification');if ~isfolder(salida),mkdir(salida);end
save(fullfile(salida,'Comparacion_emergencia_ABS.mat'),'historias','resumen','p','obstaculo','trayectoria','-v7.3');
writetable(struct2table(resumen),fullfile(salida,'Resumen.csv'));
assert(all(cellfun(@(h)max(abs(h.delta))<1e-8,historias)));
assert(all(cellfun(@(h)max(abs(h.z(:,2)))<1e-6,historias)));
graficarComparacion(historias,resumen,obstaculo,salida);

function graficarComparacion(hs,r,obst,salida)
colores=[.9 .25 .08;.05 .4 .85];nombres={'Emergencia sin ABS','Emergencia con ABS'};
fig=figure('Visible','off','Color','w','Position',[20 20 1500 950]);tiledlayout(2,2,'TileSpacing','compact');
nexttile([1 2]);hold on;grid on;
for j=1:2
 h=hs{j};plot(h.z(:,1),h.z(:,2),'Color',colores(j,:),'LineWidth',2.2,'LineStyle',charEstilo(j));
 plot(h.z(h.activacion,1),h.z(h.activacion,2),'ko','MarkerFaceColor','y','HandleVisibility','off');
 pos=h.z(end,1:2);psi=h.z(end,3);R=[cos(psi) -sin(psi);sin(psi) cos(psi)];pol=[1 -.7;1 .7;-1 .7;-1 -.7;1 -.7]*R'+pos;
 plot(pos(1),pos(2),'o','Color',colores(j,:),'MarkerSize',10,'LineWidth',1.5,'HandleVisibility','off');
 if isfinite(h.detencionLong)
  pos=h.z(h.detencionLong,1:2);plot(pos(1),pos(2),'s','Color',colores(j,:),'MarkerFaceColor',colores(j,:),'HandleVisibility','off');
 end
end
plot([0 obst.X],[0 0],'k--','HandleVisibility','off');xline(obst.X,':k','Obstáculo X=80 m','HandleVisibility','off');
legend(nombres,'Location','northwest');xlabel('X [m]');ylabel('Y [m]');
title({'Trayectorias reales durante 12 s | círculo: activación | cuadrado: vx < 0,1 m/s | círculo de color: estado final (trayectorias superpuestas en Y=0)', ...
 'Sin sensores ni estimador: ambas trayectorias deben permanecer en Y=0.'});
xlim([35 82]);ylim([min(cellfun(@(h)min(h.z(:,2)),hs))-1 max(cellfun(@(h)max(h.z(:,2)),hs))+1]);
nexttile;hold on;grid on;for j=1:2,h=hs{j};plot(h.t,hypot(h.z(:,4),h.z(:,5)),'Color',colores(j,:),'LineWidth',1.6);end
yline(.1,':k','Umbral detención');xlabel('Tiempo [s]');ylabel('Rapidez real [m/s]');title('Detención total: incluye velocidad lateral');
nexttile;hold on;grid on;for j=1:2,h=hs{j};i=h.activacion:numel(h.t);plot(h.t(i)-h.t(h.activacion),h.distancia(i)-h.distancia(h.activacion),'Color',colores(j,:),'LineWidth',1.7);end
xlabel('Tiempo desde activación [s]');ylabel('Recorrido real desde activación [m]');title('Recorrido desde activación: frenada puramente longitudinal');
sgtitle(sprintf('Emergencia sin sensores ni estimador: estado real directo, v inicial 20 m/s.\nRecorrido hasta vx<0,1: sin ABS %.2f m | con ABS %.2f m. Mejora %.2f m (%.1f%%).', ...
 r(1).recorrido_hasta_detencion_longitudinal_m,r(2).recorrido_hasta_detencion_longitudinal_m, ...
 r(1).recorrido_hasta_detencion_longitudinal_m-r(2).recorrido_hasta_detencion_longitudinal_m, ...
 100*(1-r(2).recorrido_hasta_detencion_longitudinal_m/r(1).recorrido_hasta_detencion_longitudinal_m)),'FontSize',12);
exportgraphics(fig,fullfile(salida,'Comparacion_trayectoria_y_distancia_emergencia_ABS.png'),'Resolution',160);close(fig);
end

function estilo=charEstilo(j)
if j==1,estilo='-';else,estilo='--';end
end
