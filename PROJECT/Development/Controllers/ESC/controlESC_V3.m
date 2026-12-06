function [delta,freno,mem,info]=controlESC_V3(est,deltaNominal,fuerzas,p,mem,dt,pista)
% ESC V3: umbrales de activación/desactivación variables con velocidad.
% Corrección de dirección conserva +/-3 grados y el predictor anterior.
% Frenada selectiva conserva el corte total de tracción del coordinador.
% Predictor bicicleta saturado de 0.30 s, actualizado cada 10 ms.
% Solo recibe estimaciones, órdenes, parámetros nominales y circuito conocido.
% No recibe estados ni telemetría verdadera de planta. No modifica Q.
c=p.esc;limiteCorreccion=c.direccionMaxima;
if isempty(mem)
 mem=struct('vx',est.vx,'vy',est.vy,'r',est.r,'rRef',0,'activo',false, ...
  'correccion',0,'objetivo',0,'reloj',Inf,'freno',zeros(1,4),'viable',true);
end
mem.vx=mem.vx+(1-exp(-dt/.08))*(est.vx-mem.vx);
mem.vy=mem.vy+(1-exp(-dt/.08))*(est.vy-mem.vy);
mem.r=mem.r+(1-exp(-dt/.03))*(est.r-mem.r);
v=max(mem.vx,2);Ku=p.m/p.L*(p.lt/p.Cad-p.ld/p.Cat);
objetivoR=mem.vx*deltaNominal/(p.L+Ku*mem.vx^2);
limiteR=.85*min(p.muw)*p.g/v;objetivoR=max(-limiteR,min(limiteR,objetivoR));
mem.rRef=mem.rRef+(1-exp(-dt/.08))*(objetivoR-mem.rRef);
beta=atan2(mem.vy,max(mem.vx,.1));
% Deriva estacionaria del bicicleta lineal: no se exige beta=0 en curva.
betaRef=atan(p.lt*mem.rRef/v-p.m*p.ld*v*mem.rRef/(p.L*p.Cat));
betaRef=max(-deg2rad(5),min(deg2rad(5),betaRef));
errorBeta=beta-betaRef;errorR=mem.rRef-mem.r;
% Velocidad longitudinal estimada y filtrada, en km/h. No usa la verdad física.
velocidadKmh=3.6*max(mem.vx,0);
[umbralR,umbralBeta,soltarR,soltarBeta,factorUmbral]=umbralesVelocidadV3(velocidadKmh);
if mem.vx<2,mem.activo=false;
elseif ~mem.activo,mem.activo=abs(errorR)>umbralR||abs(errorBeta)>umbralBeta;
elseif abs(errorR)<soltarR&&abs(errorBeta)<soltarBeta,mem.activo=false;
end
% Capacidad nominal con transferencia estimada, común a todas las candidatas.
z=est.zControl;dx=p.m*z(7)*p.hcg/p.L;dd=p.kRoll*p.m*z(8)*p.hcg/p.td;dr=(1-p.kRoll)*p.m*z(8)*p.hcg/p.tt;
Fz=p.Fzw0+[-dx/2 -dx/2 dx/2 dx/2]+[-dd dd -dr dr];Fz=max(Fz,0);
capacidad=p.muw.*Fz.*z(13:16).';
capLateral=sqrt(max(capacidad.^2-min(abs(fuerzas),capacidad).^2,0));
% El predictor usa la misma ley lateral en todas las candidatas; es aproximado.
mem.reloj=mem.reloj+dt;
if mem.activo&&mem.reloj>=.01
 mem.reloj=0;
 [~,idx]=min(sum((pista.centro-[est.X est.Y]).^2,2));
 normal=[-pista.tangente(idx,2) pista.tangente(idx,1)];
 errorLateral=dot([est.X est.Y]-pista.centro(idx,:),normal);
 errorPsi=atan2(sin(est.psi-atan2(pista.tangente(idx,2),pista.tangente(idx,1))),cos(est.psi-atan2(pista.tangente(idx,2),pista.tangente(idx,1))));
 candidatos=unique([linspace(-limiteCorreccion,limiteCorreccion,7) mem.correccion]);
 mejor=Inf;mejorCorreccion=0;mejorViable=false;
 for correccion=candidatos
  solicitada=max(-.5,min(.5,deltaNominal+correccion));
  [coste,viable]=predecir(mem.vy,mem.r,v,deltaNominal,correccion,mem.correccion,mem.rRef,betaRef,errorLateral,errorPsi,capLateral,p);
  coste=coste+.15*(correccion/limiteCorreccion)^2+.2*((correccion-mem.correccion)/limiteCorreccion)^2;
  % Prioridad estricta: si existe una candidata viable, preferirla a
  % cualquier otra no viable aunque esta última tenga menor coste nominal.
  if (viable&&~mejorViable)||((viable==mejorViable)&&coste<mejor)
   mejor=coste;mejorCorreccion=correccion;mejorViable=viable;
  end
 end
 mem.objetivo=mejorCorreccion;mem.viable=mejorViable;
elseif ~mem.activo
 mem.objetivo=0;mem.viable=true;
end
% La corrección y su retirada son continuas, con límite de rapidez explícito.
incremento=(1-exp(-dt/.05))*(mem.objetivo-mem.correccion);
mem.correccion=mem.correccion+max(-1.5*dt,min(1.5*dt,incremento));
delta=max(-.5,min(.5,deltaNominal+mem.correccion));
Fdel=sum(capLateral(1:2));
FyNominal=lateralDelantera(deltaNominal,mem.vy,mem.r,v,Fdel,p);
FyCorregida=lateralDelantera(delta,mem.vy,mem.r,v,Fdel,p);
momentoDireccion=p.ld*(FyCorregida-FyNominal);
momentoNecesario=max(-1000,min(1000,c.Kr*errorR+c.Kbeta*errorBeta));
residual=max(-1000,min(1000,momentoNecesario-momentoDireccion));
objetivoFreno=zeros(1,4);rueda=0;
if mem.activo&&~mem.viable&&abs(residual)>30
 sobre=mem.r*mem.rRef>0&&abs(mem.r)>abs(mem.rRef);
 if sobre||abs(errorBeta)>deg2rad(5),candidatas=1:2;else,candidatas=3:4;end
 dw=angulosAckermann(delta,p);palanca=p.yw.*cos(dw)-p.xw.*sin(dw);
 validas=candidatas(palanca(candidatas)*residual>0);
 if ~isempty(validas)
  [~,j]=max(abs(palanca(validas)));rueda=validas(j);
  objetivoFreno(rueda)=min(c.frenoMaximo,abs(residual/palanca(rueda)));
 end
end
tau=c.tauAplicacion*ones(1,4);tau(objetivoFreno<mem.freno)=c.tauDescarga;
mem.freno=mem.freno+(1-exp(-dt./tau)).*(objetivoFreno-mem.freno);mem.freno(mem.freno<.1)=0;
freno=mem.freno;
info=struct('activo',mem.activo||any(freno>0)||abs(mem.correccion)>1e-4, ...
 'direccionActiva',abs(mem.correccion)>1e-4,'rRef',mem.rRef,'beta',beta,'betaRef',betaRef, ...
 'version','V3','velocidadUmbralKmh',velocidadKmh,'factorUmbral',factorUmbral, ...
 'umbralGuinada',umbralR,'umbralDeriva',umbralBeta,'soltarGuinada',soltarR,'soltarDeriva',soltarBeta, ...
 'momentoSolicitado',momentoNecesario,'momentoResidual',residual,'rueda',rueda,'viable',mem.viable);
end
function [coste,viable]=predecir(vy,r,v,nominal,objetivo,correccion,rRef,betaRef,ey,epsi,cap,p)
coste=0;viable=true;h=.02;
for k=1:15
 incremento=(1-exp(-h/.05))*(objetivo-correccion);
 correccion=correccion+max(-1.5*h,min(1.5*h,incremento));
 delta=max(-.5,min(.5,nominal+correccion));
 Fdel=sum(cap(1:2));Ftras=sum(cap(3:4));
 FyDel=lateralDelantera(delta,vy,r,v,Fdel,p);
 alphaTras=-atan2(vy-p.lt*r,v);FyTras=Ftras*tanh(p.Cat*alphaTras/max(Ftras,eps));
 dvy=(FyDel*cos(delta)+FyTras)/p.m-v*r;
 dr=(p.ld*FyDel*cos(delta)-p.lt*FyTras)/p.Iz;
 vy=vy+h*dvy;r=r+h*dr;ey=ey+h*(v*sin(epsi)+vy*cos(epsi));epsi=epsi+h*(r-rRef);
 betaError=atan2(vy,v)-betaRef;
 coste=coste+((r-rRef)/.2)^2+(betaError/deg2rad(5))^2+.5*(ey/1.5)^2;
 % Criterio terminal de recuperación; no exige borrar el error en un paso.
 if abs(ey)>1.25||abs(betaError)>deg2rad(10),viable=false;end
end
viable=viable&&abs(r-rRef)<.25&&abs(betaError)<deg2rad(7)&&abs(alphaTras)<deg2rad(10);
end
function Fy=lateralDelantera(delta,vy,r,v,capacidad,p)
alpha=delta-atan2(vy+p.ld*r,v);Fy=capacidad*tanh(p.Cad*alpha/max(capacidad,eps));
end

function delta_w=angulosAckermann(delta,p)
% Ackermann ideal, orden [DI DD TI TD]. Ángulos de rueda en radianes.
% delta es el ángulo virtual delantero del modelo bicicleta, no del volante.
% Convenciones del proyecto: y positivo a la izquierda, delta positivo a
% izquierdas. La rueda interior gira más que la exterior. Traseras sin giro.
% La construcción usa un centro común sobre la prolongación del eje trasero:
% delta_i=atan2(L*sin(delta),L*cos(delta)-y_i*sin(delta)).
% Ackermann impone geometría de dirección, no alpha=0 durante la dinámica.
% p.delta_max conserva su significado de límite del ángulo virtual central;
% el ángulo real de la rueda interior puede ser mayor que ese valor.
validateattributes(delta,{'numeric'},{'real','finite','scalar'});
L=p.ld+p.lt;
validateattributes(L,{'numeric'},{'real','finite','scalar','positive'});
validateattributes(p.yw,{'numeric'},{'real','finite','vector','numel',4});
if abs(delta)>=pi/2
    error('Ackermann:AnguloInvalido','El ángulo equivalente debe estar entre -pi/2 y pi/2.');
end
if isfield(p,'direccion')&&isfield(p.direccion,'ackermann')&&~p.direccion.ackermann
    delta_w=[delta delta 0 0];return
end
if delta==0,delta_w=zeros(1,4);return;end
denominador=L*cos(delta)-p.yw(1:2).*sin(delta);
if any(denominador<=0)
    error('Ackermann:RadioInvalido','El giro solicitado sitúa el centro de giro dentro de la vía delantera.');
end
delta_w=[atan2(L*sin(delta),denominador) 0 0];
end

function [activarR,activarBeta,soltarR,soltarBeta,factor]=umbralesVelocidadV3(vKmh)
% Factor fijo 1 hasta 30 km/h; parábola hasta 0.1 a 120 km/h, constante después.
% A 30/120 km/h: entrada 0.15/0.015 rad/s y 5/0.5 grados.
% Mantiene la histéresis original: salida 0.06/0.006 rad/s y 2/0.2 grados.
normalizado=max(0,min(1,(120-vKmh)/90));
factor=.1+.9*normalizado^2;
activarR=.15*factor;activarBeta=deg2rad(5)*factor;
soltarR=.06*factor;soltarBeta=deg2rad(2)*factor;
end
