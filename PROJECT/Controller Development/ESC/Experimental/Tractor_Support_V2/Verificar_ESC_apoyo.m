function resultados=Verificar_ESC_apoyo(carpetaBase)
% Verificación de signos físicos, límites, rampas y conexión del bloque.
raiz=fileparts(mfilename('fullpath'));
for sub={'Control','Dinamica','Configuracion','Estimacion','Sensores'}
 addpath(fullfile(carpetaBase,sub{1}),'-begin');
end
addpath(carpetaBase,'-begin');addpath(raiz,'-begin');
[p,~,~]=configuracionIntegracion;p=configuracionESC(p);
dt=p.dt;f=[0 0 800 800];cap=[2000 2000 2000 2000];
for signo=[-1 1]
 apoyo=zeros(1,4);
 for k=1:100
  anterior=apoyo;
  [apoyo,momento]=calcularApoyoESC(signo*p.esc.direccionMaxima,signo*200,f,cap,p,apoyo,dt,1);
  assert(all(apoyo>=0)&&all(apoyo(1:2)==0));
  assert(all(f(3:4)-apoyo(3:4)>0));
  assert(max(abs(apoyo-anterior))<=p.esc.apoyo.rapidezMaxima*dt+1e-9);
  assert(signo*momento>=0&&nnz(apoyo)<=1);
 end
 assert(signo*momento>50,'El apoyo no genera el momento requerido.');
 assert(max(apoyo)<=150+eps);
 % Momento del producto vectorial r x F con fuerzas netas positivas.
 netas=f-apoyo;
 momentoFisico=sum(-p.yw.*netas)-sum(-p.yw.*f);
 assert(abs(momento-momentoFisico)<1e-9);
 for k=1:300
  [apoyo,~]=calcularApoyoESC(0,0,f,cap,p,apoyo,dt,0);
 end
 assert(all(apoyo==0),'El apoyo no se descarga.');
end
% No inventar momento al restar una petición todavía por encima del límite.
[apoyo,momento]=calcularApoyoESC(p.esc.direccionMaxima,200,f,ones(1,4)*100,p,zeros(1,4),dt,1);
assert(all(apoyo==0)&&momento==0);
% Cero motor y frenada de conductor: no existe tracción que reducir.
for fuerza=[0 -800]
 [apoyo,momento]=calcularApoyoESC(.03,200,[0 0 fuerza fuerza],cap,p,zeros(1,4),dt,1);
 assert(all(apoyo==0)&&momento==0);
end
% Una retirada brusca del acelerador nunca deja frenada neta por este apoyo.
[apoyo,~]=calcularApoyoESC(.03,200,[0 0 1 1],cap,p,[0 0 100 0],dt,1);
assert(all([1 1]-apoyo(3:4)>0));
% Integración: recta estable sin intervención; ayudas desconectadas intactas.
z=zeros(24,1);z(4)=20;z(9:16)=1;
est=struct('X',0,'Y',0,'psi',0,'vx',20,'vy',0,'r',0,'ax',0,'ay',0,'zControl',z);
pista=struct('centro',[0 0;10 0;20 0],'tangente',[1 0;1 0;1 0]);
ayudas=struct('TC',false,'ABS',false,'ESC',true);
[netas,delta,~,info]=coordinarAyudasExtremo(est,1600,0,p,ayudas,[],dt,pista);
assert(delta==0&&~info.ESC&&~info.apoyoActivo);
assert(max(abs(netas-[0 0 800 800]))<1e-9);
% Estados controlados para comprobar que el predictor puede elegir el apoyo.
casosConApoyo=0;casosConFreno=0;maximoApoyo=0;
for vy=[-1 -.5 0 .5 1]
 for r=[-.4 -.25 -.16 .16 .25 .4]
  est.vy=vy;est.r=r;est.zControl(5:6)=[vy;r];mem=[];
  for k=1:40
   [netas,delta,mem,info]=coordinarAyudasExtremo(est,1600,0,p,ayudas,mem,dt,pista);
   assert(all(isfinite([netas delta])));
   assert(abs(delta)<=p.esc.direccionMaxima+1e-9);
   if info.apoyoActivo
    casosConApoyo=casosConApoyo+1;maximoApoyo=max(maximoApoyo,max(info.apoyoTractor));
    assert(all(netas(3:4)>0)&&~any(info.frenoESC>0));
    assert(info.momentoApoyo*sum(p.yw.*info.apoyoTractor)>=0);
   end
   casosConFreno=casosConFreno+any(info.frenoESC>0);
  end
 end
end
% Pérdida grave: el apoyo limitado no debe sustituir la frenada de respaldo.
est.vy=6;est.r=3;est.zControl(5:6)=[6;3];mem=[];
for k=1:40
 [netas,~,mem,info]=coordinarAyudasExtremo(est,1600,0,p,ayudas,mem,dt,pista);
 casosConFreno=casosConFreno+any(info.frenoESC>0);
 if any(info.frenoESC>0)
  assert(~info.apoyoActivo&&all(netas(info.frenoESC>0)<0));
 end
end
assert(casosConApoyo>0,'El predictor nunca selecciona el nuevo apoyo.');
assert(casosConFreno>0,'El recurso de frenada selectiva no se ha ejercitado.');
% Conexión física con la planta existente: dos arranques idénticos a 20 m/s.
% Solo cambia 150 N de fuerza neta en una trasera, sin modificar la planta.
z0=inicializarEstadoSoloTraccion([0;0;0;20;0;0],p);
zIgual=z0;zIzquierda=z0;zDerecha=z0;
for k=1:50
 zIgual=pasoDinamicoSoloTraccion(zIgual,[0;0;800;800;0],p,dt);
 zIzquierda=pasoDinamicoSoloTraccion(zIzquierda,[0;0;650;800;0],p,dt);
 zDerecha=pasoDinamicoSoloTraccion(zDerecha,[0;0;800;650;0],p,dt);
end
assert(abs(zIgual(6))<1e-9);
assert(zIzquierda(6)>0&&zDerecha(6)<0,'Signo de guiñada incorrecto en la planta.');
assert(abs(zIzquierda(6)+zDerecha(6))<1e-6,'La respuesta no conserva simetría.');
resultados=struct('verificacion','Superada','pasos_con_apoyo',casosConApoyo, ...
 'pasos_con_frenada_neta',casosConFreno,'apoyo_maximo_observado_N',maximoApoyo, ...
 'prueba_planta_duracion_s',50*dt,'r_planta_resta_izquierda_rad_s',zIzquierda(6), ...
 'r_planta_resta_derecha_rad_s',zDerecha(6), ...
 'nota','Estados sintéticos: no constituyen validación de una vuelta ni calibración.');
fid=fopen(fullfile(raiz,'Verificacion.json'),'w','n','UTF-8');
fprintf(fid,'%s',jsonencode(resultados,PrettyPrint=true));fclose(fid);
disp(resultados);
end
