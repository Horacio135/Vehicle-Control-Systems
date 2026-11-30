function [resumen,archivo]=simularCircuito14(opciones)
% Lazo de 14 curvas: misma dinámica y control de la variante validada.
% Las opciones modifican configuración de ensayo; no las ecuaciones internas.
if nargin<1,opciones=struct();end
base=fileparts(mfilename('fullpath'));addpath(base,'-begin');
for sub={'Control','Dinamica','Configuracion','Sensores','Estimacion'},addpath(fullfile(base,sub{1}),'-begin');end
if isfield(opciones,'carpetaControl'),addpath(opciones.carpetaControl,'-begin');end
[p,cfg,plan]=configuracionIntegracion;p=configuracionESC(p);cfg.tiempoMaximo=600;
if isfield(opciones,'Q_sigma'),p.Q=diag(opciones.Q_sigma.^2);end
if isfield(opciones,'R_sigma'),p.R=diag(opciones.R_sigma.^2);end
if isfield(opciones,'tiempoMaximo'),cfg.tiempoMaximo=opciones.tiempoMaximo;end
usarEstimador=true;if isfield(opciones,'usarSensoresEstimador'),usarEstimador=opciones.usarSensoresEstimador;end
semilla=1;if isfield(opciones,'semilla'),semilla=opciones.semilla;end
p.esc.direccionMaxima=deg2rad(3);
plan.ayMax=11;plan.axAcel=6;plan.axFreno=12;
pista=generarCircuitoHibrido(cfg);assert(height(pista.curvas)==14);perfil=planificarVelocidad(pista,cfg.velocidadMaxima,plan);
salida=fullfile(base,'Resultados');if isfield(opciones,'salida'),salida=opciones.salida;end
if ~isfolder(salida),mkdir(salida);end
dt=p.dt;N=ceil(cfg.tiempoMaximo/dt);rng(semilla,'twister');
z=inicializarEstadoSoloTraccion([pista.centro(1,:)';atan2(pista.tangente(1,2),pista.tangente(1,1));0;0;0],p);
memEstimador=struct('xh',z(1:5),'P',eye(5)*1e-3);
if usarEstimador
 med=sensores(z,struct('ax',z(7),'ay',z(8),'delta_equivalente',0),p,1);
else
 med=struct('acc_x',NaN,'acc_y',NaN,'gyro',NaN,'gps_X',NaN,'gps_Y',NaN,'delta',NaN,'hay_gps',false);
end
memCapacidad=[];memLong=[];memLat=[];memAyudas=[];uAnterior=zeros(5,1);
ayudas=struct('ABS',true,'TC',true,'ESC',true);
for nombreAyuda={'ABS','TC','ESC'},if isfield(opciones,nombreAyuda{1}),ayudas.(nombreAyuda{1})=opciones.(nombreAyuda{1});end;end
h=struct('t',zeros(N,1),'z',zeros(N,24),'estimado',zeros(N,7), ...
 'medidas',nan(N,7),'covarianza',zeros(N,7),'capacidad_estimada',zeros(N,4), ...
 'fuerzas',zeros(N,4),'Fx',zeros(N,4),'Fy',zeros(N,4),'capacidad',zeros(N,4));
for nombre={'error','error_estimado','avance','distancia','vRef','delta','nominal','ABS','TC','ESC','proyeccion_cargas','delta_nominal','delta_ESC','ESC_direccion','ESC_freno','prediccion_viable','beta_referencia','momento_residual'},h.(nombre{1})=zeros(N,1);end
h.motivo='Límite de tiempo';avance=0;distancia=0;sPrev=0;idxReal=1;idxEst=1;
for k=1:N
 paso=dt;if k==1,paso=0;end
 if usarEstimador
  [est,memEstimador]=estimadorEstado(med,uAnterior,p,memEstimador,paso);
 else
  est=struct('X',z(1),'Y',z(2),'psi',z(3),'vx',z(4),'vy',z(5), ...
   'r',z(6),'ax',z(7),'ay',z(8),'delta',uAnterior(5),'hay_direccion',true);
  memEstimador.P=zeros(7);
 end
 [cap,memCapacidad]=estimarCapacidadControl(est,uAnterior,p,memCapacidad,paso);
 est.zControl=adaptarEntradaControl(est,cap);
 [errorEst,sControl,idxEst]=proyectarCircuito([est.X est.Y],pista);
 vRef=sqrt(interp1([perfil.s;perfil.longitud],[perfil.v.^2;perfil.v(1)^2],sControl,'linear'));
 [delta,memLat]=controlLateral(est,pista.centro,p,memLat);
 integralAntes=0;if ~isempty(memLong),integralAntes=memLong.e_int;end
 [nominal,memLong]=controlLongitudinal(est,struct('v_set',vRef),p,memLong,dt);
 deltaNominal=delta;
 [f,delta,memAyudas,info]=coordinarAyudasExtremo(est,nominal,deltaNominal,p,ayudas,memAyudas,dt,pista);
 % Conservación de la demanda motriz; antiwindup solo de la integral.
 if info.ESC&&nominal>0,memLong.e_int=integralAntes;end
 % La verdad de planta se usa únicamente para integrar y evaluar.
 [errorReal,sReal,idxReal]=proyectarCircuito(z(1:2)',pista);
 ds=sReal-sPrev;if ds<-pista.longitud/2,ds=ds+pista.longitud;end
 if ds>pista.longitud/2,ds=ds-pista.longitud;end
 avance=avance+ds;sPrev=sReal;
 try
  [zn,tele]=pasoDinamicoSoloTraccion(z,[f(:);delta],p,dt);
 catch fallo
  h.motivo=['Fallo físico/numérico: ' fallo.identifier ' ' fallo.message];k=k-1;break;
 end
 assert(all(isfinite(zn))&&all(tele.Fzw>=0));
 h.t(k)=(k-1)*dt;h.z(k,:)=z';h.estimado(k,:)=[est.X est.Y est.psi est.vx est.vy est.ay est.delta];
 h.medidas(k,:)=[med.acc_x med.acc_y med.gyro med.gps_X med.gps_Y med.delta med.hay_gps];
 h.covarianza(k,:)=diag(memEstimador.P)';h.capacidad_estimada(k,:)=cap.Fmax_w;
 h.error(k)=errorReal;h.error_estimado(k)=errorEst;h.avance(k)=avance;h.distancia(k)=distancia;
 h.vRef(k)=vRef;h.delta(k)=delta;h.nominal(k)=nominal;h.fuerzas(k,:)=f;
 h.Fx(k,:)=tele.Fxw;h.Fy(k,:)=tele.Fyw;h.capacidad(k,:)=tele.Fmax_w;
 h.delta_nominal(k)=deltaNominal;h.delta_ESC(k)=delta-deltaNominal;h.ESC_direccion(k)=info.direccionActiva;h.ESC_freno(k)=info.frenoActivo;h.prediccion_viable(k)=info.viable;h.beta_referencia(k)=info.betaRef;h.momento_residual(k)=info.momentoResidual;
 h.ABS(k)=info.ABS;h.TC(k)=info.TC;h.ESC(k)=info.ESC;h.proyeccion_cargas(k)=cap.cargas_proyectadas;
 if mod(k,10000)==0,fprintf('Lazo completo: %.1f s | %.1f%% | error %.2f m | estimacion %.2f m\n',h.t(k),100*avance/pista.longitud,errorReal,hypot(est.X-z(1),est.Y-z(2)));end
 if avance>=pista.longitud&&distancia>.95*pista.longitud,h.motivo='Vuelta completada';break;end
 if abs(errorReal)>cfg.errorAbandono,h.motivo='Salida: error lateral superior al umbral de 10 m';break;end

 if usarEstimador,med=sensores(zn,tele,p,k+1);end;uAnterior=[f(:);delta];distancia=distancia+norm(zn(1:2)-z(1:2));z=zn;
end
assert(k>0);for campo=fieldnames(h)',v=h.(campo{1});if isnumeric(v)&&size(v,1)==N,h.(campo{1})=v(1:k,:);end;end
resumen=struct('finalizacion',h.motivo,'tiempo_s',h.t(end),'avance_pct',100*h.avance(end)/pista.longitud, ...
 'error_lateral_max_m',max(abs(h.error)),'rmse_posicion_estimador_m',sqrt(mean(sum((h.estimado(:,1:2)-h.z(:,1:2)).^2,2))), ...
 'ABS_s',sum(h.ABS)*dt,'TC_s',sum(h.TC)*dt,'ESC_s',sum(h.ESC)*dt,'proyecciones_carga',sum(h.proyeccion_cargas),'porcentaje_CG_fuera_corredor',100*mean(abs(h.error)>cfg.ancho/2),'Q',p.Q,'velocidad_max_ms',max(h.z(:,4)),'referencia_max_ms',max(h.vRef),'porcentaje_tiempo_ESC',100*mean(h.ESC),'horizonte_max_s',cfg.tiempoMaximo);
resumen.R=p.R;resumen.gps_sigma=p.gps_sigma;resumen.semilla=semilla;resumen.sensores_estimador=usarEstimador;resumen.ESC_direccion_s=sum(h.ESC_direccion)*dt;resumen.ESC_freno_s=sum(h.ESC_freno)*dt;resumen.correccion_direccion_max_grados=max(abs(h.delta_ESC))*180/pi;resumen.limite_correccion_grados=p.esc.direccionMaxima*180/pi;
archivo=fullfile(salida,'Circuito14_lazo_completo.mat');
save(archivo,'h','p','plan','pista','perfil','ayudas','resumen','-v7.3');
fid=fopen(fullfile(salida,'Resumen.json'),'w','n','UTF-8');fprintf(fid,'%s',jsonencode(resumen,PrettyPrint=true));fclose(fid);disp(resumen);


end

function pista=generarCircuitoHibrido(cfg)
vertices=[0 0;180 0;180 60;155 60;155 40;130 40;130 75; ...
    100 75;100 57;78 57;78 100;0 100; ...
    40*cosd(250) 100+40*sind(250);-40 30];
radios=[12 4 12 6 5 5 9 8 5 5 10 3.5 10 12]';
n=size(vertices,1); entrada=zeros(n,2); salida=entrada; centros=entrada;
angulos=zeros(n,1); giros=zeros(n,1);
for i=1:n
    ant=mod(i-2,n)+1; sig=mod(i,n)+1;
    a=vertices(i,:)-vertices(ant,:); a=a/norm(a);
    b=vertices(sig,:)-vertices(i,:); b=b/norm(b);
    giros(i)=atan2(a(1)*b(2)-a(2)*b(1),dot(a,b));
    d=radios(i)*tan(abs(giros(i))/2);
    entrada(i,:)=vertices(i,:)-d*a; salida(i,:)=vertices(i,:)+d*b;
    centros(i,:)=entrada(i,:)+sign(giros(i))*radios(i)*[-a(2) a(1)];
    angulos(i)=atan2(entrada(i,2)-centros(i,2),entrada(i,1)-centros(i,1));
end
xy=salida(1,:); tangente=[1 0]; curvatura=0;
for iter=1:n
    i=mod(iter,n)+1; ant=mod(i-2,n)+1;
    desde=salida(ant,:); hasta=entrada(i,:);
    tramo=hasta-desde; longitud=norm(tramo); direccion=tramo/longitud;
    assert(dot(tramo,vertices(i,:)-vertices(ant,:))>0,'Corner radii encroach on a straight segment.');
    np=max(1,ceil(longitud/cfg.pasoTrayectoria));
    q=(1:np)'/np;
    xy=[xy;desde+q.*tramo];
    tangente=[tangente;repmat(direccion,np,1)];
    curvatura=[curvatura;zeros(np,1)];
    np=max(2,ceil(abs(giros(i))*radios(i)/cfg.pasoTrayectoria));
    theta=angulos(i)+giros(i)*(1:np)'/np;
    xy=[xy;centros(i,:)+radios(i)*[cos(theta) sin(theta)]];
    tangente=[tangente;sign(giros(i))*[-sin(theta) cos(theta)]];
    curvatura=[curvatura;repmat(sign(giros(i))/radios(i),np,1)];
end
assert(norm(xy(end,:)-xy(1,:))<1e-9,'The circuit does not close.');
xy(end,:)=[]; tangente(end,:)=[]; curvatura(end)=[];
normal=[-tangente(:,2) tangente(:,1)];
s=[0;cumsum(vecnorm(diff(xy),2,2))];
longitud=s(end)+norm(xy(end,:)-xy(1,:));
izq=xy+cfg.ancho/2*normal; der=xy-cfg.ancho/2*normal;
sConos=(0:cfg.pasoConos:longitud-1e-9)';
pista.centro=xy; pista.s=s; pista.longitud=longitud;
pista.tangente=tangente; pista.curvatura=curvatura;
pista.bordeIzq=izq; pista.bordeDer=der;
pista.conoIzq=interp1([s;longitud],[izq;izq(1,:)],sConos);
pista.conoDer=interp1([s;longitud],[der;der(1,:)],sConos);
pista.segmentoA=xy; pista.segmentoB=circshift(xy,-1,1);
pista.segmentoD=pista.segmentoB-pista.segmentoA;
pista.segmentoL=vecnorm(pista.segmentoD,2,2);
sentido=repmat("izquierda",n,1); sentido(giros<0)="derecha";
tipo=repmat("exterior",n,1); tipo(giros<0)="interior";
pista.curvas=table((1:n)',radios,sentido,tipo,centros(:,1),centros(:,2), ...
    'VariableNames',{'Curva','Radio_m','Sentido','Tipo','CentroX_m','CentroY_m'});
pista.curvas.Angulo_deg=abs(rad2deg(giros));
pista.rectaAntes90_m=norm(entrada(2,:)-salida(1,:));
pista.chicane=[4 5];
end

function [ect,sActual,idx]=proyectarCircuito(pos,pista)
rel=pos-pista.segmentoA;
q=sum(rel.*pista.segmentoD,2)./pista.segmentoL.^2;
q=min(max(q,0),1);
pie=pista.segmentoA+q.*pista.segmentoD;
[~,idx]=min(sum((pos-pie).^2,2));
d=pos-pie(idx,:); tang=pista.segmentoD(idx,:)/pista.segmentoL(idx);
ect=-tang(2)*d(1)+tang(1)*d(2);
sActual=mod(pista.s(idx)+q(idx)*pista.segmentoL(idx),pista.longitud);
end

function perfil=planificarVelocidad(pista,vMax,cfg)
validateattributes(vMax,{'numeric'},{'scalar','positive','finite'});
validateattributes(cfg.ayMax,{'numeric'},{'scalar','positive','finite'});
validateattributes(cfg.axAcel,{'numeric'},{'scalar','positive','finite'});
validateattributes(cfg.axFreno,{'numeric'},{'scalar','positive','finite'});
kappa=abs(pista.curvatura(:)); ds=pista.segmentoL(:); n=numel(kappa);
vLim=vMax*ones(n,1); curva=kappa>1e-9;
vLim(curva)=min(vMax,sqrt(cfg.ayMax./kappa(curva)));
v2=vLim.^2;
converge=false;
for iter=1:200
    anterior=v2;
    for i=n:-1:1
        j=mod(i,n)+1;
        v2(i)=min(v2(i),v2(j)+2*cfg.axFreno*ds(i));
    end
    for i=1:n
        j=mod(i,n)+1;
        v2(j)=min(v2(j),v2(i)+2*cfg.axAcel*ds(i));
    end
    if max(abs(v2-anterior))<1e-10, converge=true; break; end
end
assert(converge,'The periodic speed profile did not converge.');
perfil.v=sqrt(max(v2,0)); perfil.vLimCurvatura=vLim;
perfil.vMax=vMax; perfil.iteraciones=iter;
perfil.axTramo=(circshift(v2,-1)-v2)./(2*ds);
perfil.ayEstimada=v2.*kappa;
perfil.s=pista.s; perfil.longitud=pista.longitud;
end

function v=consultarPerfil(perfil,s)
s=mod(s,perfil.longitud);
v=sqrt(max(0,interp1([perfil.s;perfil.longitud], ...
    [perfil.v.^2;perfil.v(1)^2],s,'linear')));
end


