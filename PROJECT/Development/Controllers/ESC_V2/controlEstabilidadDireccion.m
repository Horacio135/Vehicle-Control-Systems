function [delta,freno,mem,info]=controlEstabilidadDireccion(est,deltaNominal,fuerzas,p,mem,dt,pista)
% ESC V2: dirección y apoyo tractor; frenada neta si no hay recuperación viable.
% Predictor bicicleta saturado de 0.30 s, actualizado cada 10 ms.
% Solo recibe estimaciones, órdenes, parámetros nominales y circuito conocido.
% No recibe estados ni telemetría verdadera de planta. No modifica Q.
c=p.esc;limiteCorreccion=c.direccionMaxima;
if isempty(mem)
 mem=struct('vx',est.vx,'vy',est.vy,'r',est.r,'rRef',0,'activo',false, ...
  'correccion',0,'objetivo',0,'reloj',Inf,'freno',zeros(1,4),'viable',true);
end
if ~isfield(mem,'apoyo'),mem.apoyo=zeros(1,4);end
if ~isfield(mem,'gananciaApoyo'),mem.gananciaApoyo=0;end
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
if mem.vx<2,mem.activo=false;
elseif ~mem.activo,mem.activo=abs(errorR)>.15||abs(errorBeta)>deg2rad(5);
elseif abs(errorR)<.06&&abs(errorBeta)<deg2rad(2),mem.activo=false;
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
 mejor=Inf;mejorCorreccion=0;mejorViable=false;mejorGanancia=0;
 for correccion=candidatos
  for ganancia=[0 .5 1]
  [coste,viable]=predecir(mem.vy,mem.r,v,deltaNominal,correccion,mem.correccion,mem.rRef,betaRef,errorLateral,errorPsi,capacidad,fuerzas,mem.apoyo,ganancia,p);
  coste=coste+.15*(correccion/limiteCorreccion)^2+.2*((correccion-mem.correccion)/limiteCorreccion)^2;
  % Prioridad estricta: si existe una candidata viable, preferirla a
  % cualquier otra no viable aunque esta última tenga menor coste nominal.
  if (viable&&~mejorViable)||((viable==mejorViable)&&coste<mejor)
   mejor=coste;mejorCorreccion=correccion;mejorViable=viable;mejorGanancia=ganancia;
  end
  end
 end
 mem.objetivo=mejorCorreccion;mem.viable=mejorViable;mem.gananciaApoyo=mejorGanancia;
elseif ~mem.activo
 mem.objetivo=0;mem.viable=true;mem.gananciaApoyo=0;
end
% La corrección y su retirada son continuas, con límite de rapidez explícito.
incremento=(1-exp(-dt/.05))*(mem.objetivo-mem.correccion);
mem.correccion=mem.correccion+max(-1.5*dt,min(1.5*dt,incremento));
delta=max(-.5,min(.5,deltaNominal+mem.correccion));
Fdel=sum(capLateral(1:2));
FyNominal=lateralDelantera(deltaNominal,mem.vy,mem.r,v,Fdel,p);
FyCorregida=lateralDelantera(delta,mem.vy,mem.r,v,Fdel,p);
momentoDireccion=p.ld*(FyCorregida*cos(delta)-FyNominal*cos(deltaNominal));
momentoNecesario=max(-1000,min(1000,c.Kr*errorR+c.Kbeta*errorBeta));
residual=max(-1000,min(1000,momentoNecesario-momentoDireccion));
residualSinApoyo=residual;
residualApoyo=residual;if ~mem.activo,residualApoyo=0;end
[mem.apoyo,momentoApoyo]=calcularApoyoESC(mem.correccion,residualApoyo,fuerzas,capacidad,p,mem.apoyo,dt,mem.gananciaApoyo);
residual=max(-1000,min(1000,residual-momentoApoyo));
objetivoFreno=zeros(1,4);rueda=0;
if mem.activo&&~mem.viable&&abs(residualSinApoyo)>30
 % La frenada neta tiene prioridad. No descontar un apoyo que se retirará.
 residual=residualSinApoyo;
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
if any(mem.freno>0)
 mem.apoyo(:)=0;momentoApoyo=0;residual=residualSinApoyo;
end
freno=mem.freno;
info=struct('activo',mem.activo||any(freno>0)||abs(mem.correccion)>1e-4, ...
 'direccionActiva',abs(mem.correccion)>1e-4,'rRef',mem.rRef,'beta',beta,'betaRef',betaRef, ...
 'momentoSolicitado',momentoNecesario,'momentoResidual',residual,'rueda',rueda,'viable',mem.viable, ...
 'apoyoTractor',mem.apoyo,'momentoApoyo',momentoApoyo,'gananciaApoyo',mem.gananciaApoyo);
info.activo=info.activo||any(mem.apoyo>0);
end
function [coste,viable]=predecir(vy,r,v,nominal,objetivo,correccion,rRef,betaRef,ey,epsi,capacidad,fuerzas,apoyo,ganancia,p)
coste=0;viable=true;h=.02;
for k=1:15
 incremento=(1-exp(-h/.05))*(objetivo-correccion);
 correccion=correccion+max(-1.5*h,min(1.5*h,incremento));
 delta=max(-.5,min(.5,nominal+correccion));
 cap=sqrt(max(capacidad.^2-min(abs(fuerzas),capacidad).^2,0));
 FyBase=lateralDelantera(nominal,vy,r,v,sum(cap(1:2)),p);
 FyDir=lateralDelantera(delta,vy,r,v,sum(cap(1:2)),p);
 momentoDireccion=p.ld*(FyDir*cos(delta)-FyBase*cos(nominal));
 necesario=max(-1000,min(1000,p.esc.Kr*(rRef-r)+p.esc.Kbeta*(atan2(vy,v)-betaRef)));
 [apoyo,momentoApoyo]=calcularApoyoESC(correccion,necesario-momentoDireccion,fuerzas,capacidad,p,apoyo,h,ganancia);
 % El predictor considera las fuerzas netas y el momento del apoyo.
 netas=fuerzas-apoyo;
 cap=sqrt(max(capacidad.^2-min(abs(netas),capacidad).^2,0));
 Fdel=sum(cap(1:2));Ftras=sum(cap(3:4));
 FyDel=lateralDelantera(delta,vy,r,v,Fdel,p);
 alphaTras=-atan2(vy-p.lt*r,v);FyTras=Ftras*tanh(p.Cat*alphaTras/max(Ftras,eps));
 dvy=(FyDel*cos(delta)+FyTras)/p.m-v*r;
 dr=(p.ld*FyDel*cos(delta)-p.lt*FyTras+momentoApoyo)/p.Iz;
 vy=vy+h*dvy;r=r+h*dr;ey=ey+h*(v*sin(epsi)+vy*cos(epsi));epsi=epsi+h*(r-rRef);
 betaError=atan2(vy,v)-betaRef;
 coste=coste+((r-rRef)/.2)^2+(betaError/deg2rad(5))^2+.5*(ey/1.5)^2;
 coste=coste+.05*sum((apoyo/max(p.esc.apoyo.fuerzaMaxima,eps)).^2);
 % Se conserva la hipótesis anterior de vx constante en los 0.30 s.
 % Criterio terminal de recuperación; no exige borrar el error en un paso.
 if abs(ey)>1.25||abs(betaError)>deg2rad(10),viable=false;end
end
viable=viable&&abs(r-rRef)<.25&&abs(betaError)<deg2rad(7)&&abs(alphaTras)<deg2rad(10);
end
function Fy=lateralDelantera(delta,vy,r,v,capacidad,p)
alpha=delta-atan2(vy+p.ld*r,v);Fy=capacidad*tanh(p.Cad*alpha/max(capacidad,eps));
end
