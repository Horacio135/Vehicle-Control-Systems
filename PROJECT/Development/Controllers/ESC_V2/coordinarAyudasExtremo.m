function [f,delta,mem,info]=coordinarAyudasExtremo(est,nominal,delta,p,ayudas,mem,dt,pista)
% ESC V2: apoyo leve resta tracción; frenada neta conserva el recurso anterior.
if isempty(mem),mem=struct('ABS',[],'ESC',[]);end
if nominal>=0,f=nominal*p.drive_w;else,f=nominal*p.brake_w;end
info=struct('TC',false,'ABS',false,'ESC',false,'rRef',NaN,'beta',atan2(est.vy,est.vx), ...
 'momento',0,'seleccion',0,'frenoESC',zeros(1,4),'factorABS',ones(1,4),'direccionActiva',false,'frenoActivo',false,'viable',true,'betaRef',0,'momentoResidual',0);
info.apoyoTractor=zeros(1,4);info.apoyoActivo=false;info.momentoApoyo=0;
if ayudas.TC && nominal>0
 [f(3:4),it]=controlTraccion(f(3:4),est.zControl,p,dt);f(3:4)=min(f(3:4));
 info.TC=any(it.limitadas);
end
if ayudas.ESC
 [delta,freno,mem.ESC,ie]=controlEstabilidadDireccion(est,delta,f,p,mem.ESC,dt,pista);
 info.direccionActiva=ie.direccionActiva;info.frenoActivo=any(freno>0);info.viable=ie.viable;info.betaRef=ie.betaRef;info.momentoResidual=ie.momentoResidual;
 info.ESC=ie.activo;info.rRef=ie.rRef;info.momento=ie.momentoSolicitado;
 info.seleccion=ie.rueda;info.frenoESC=freno;
 info.apoyoTractor=ie.apoyoTractor;info.apoyoActivo=any(ie.apoyoTractor>0);
 info.momentoApoyo=ie.momentoApoyo;
 % Apoyo antes de la frenada neta. No activa la reducción al 50% de la opuesta.
 % El motor mantiene el reparto inicial: esta resta representa el freno leve.
 f=f-ie.apoyoTractor;
 if ie.activo
  % Solo se retira la tracción de la rueda que recibe frenada ESC.
  frenadas=freno>0;
  % Reducción solo de tracción positiva en traseras no frenadas.
  if any(frenadas(3:4))
   motricesLibres=[false false ~frenadas(3:4)] & (f>0);
   f(motricesLibres)=0.50*f(motricesLibres);
  end
  f(frenadas)=min(f(frenadas),0)-freno(frenadas);
 end
end
if ayudas.ABS && any(f<0)
 [f,ia,mem.ABS]=controlABS(f,est.zControl,p,mem.ABS,dt);
 info.ABS=any(ia.limitadas);info.factorABS=ia.factorAplicado;
else
 mem.ABS=[];
end
assert(all(f(1:2)<=0)); % Solo las traseras pueden impulsar.
assert(all(f(info.frenoESC>0)<=0));
if info.apoyoActivo
 assert(~any(info.frenoESC>0));
 assert(all(f(3:4)>0),'El apoyo leve no puede producir frenada neta.');
end
end
