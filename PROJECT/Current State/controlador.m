function [f,delta,mem,info]=controlador(est,ref,pista,obstaculo,p,mem,dt,ayudas)
% Bloque mayor. Solo llama a subbloques del tercer nivel de archivos.
% ref.v_set [m/s]; salida f [DI DD TI TD, N], delta [rad].
% Las memorias predichas pertenecen al control; no se lee z real.
if isempty(mem)
 mem=struct('capacidad',[],'longitudinal',[],'lateral',[],'ayudas',[], ...
  'emergencia',struct('latched',false),'uAnterior',zeros(5,1),'primera',true);
end
paso=dt;if mem.primera,paso=0;end
[cap,mem.capacidad]=estimarCapacidadControl(est,mem.uAnterior,p,mem.capacidad,paso);
est.zControl=adaptarEntradaControl(est,cap);
[deltaNominal,mem.lateral]=controlLateral(est,pista.centro,p,mem.lateral);
integralAntes=0;if ~isempty(mem.longitudinal),integralAntes=mem.longitudinal.e_int;end
[nominal,mem.longitudinal]=controlLongitudinal(est,ref,p,mem.longitudinal,dt);
% La emergencia sustituye la demanda nominal. El ABS final sigue activo.
activa=mem.emergencia.latched;fEmergencia=-p.Fx_brake_max;dEmergencia=deltaNominal;
if ~isempty(obstaculo)
 [fEmergencia,dEmergencia,activa,mem.emergencia]=emergencia(est,obstaculo,deltaNominal,p,mem.emergencia);
end
demanda=nominal;direccion=deltaNominal;habilitadas=ayudas;
if activa
 demanda=fEmergencia;direccion=dEmergencia;habilitadas.TC=false;habilitadas.ESC=false;
 if ~isempty(mem.ayudas),mem.ayudas.ESC=[];end
end
[f,delta,mem.ayudas,info]=coordinarDemandas(est,demanda,direccion,p,habilitadas,mem.ayudas,dt,pista);
% Mismo antiwindup del lazo seleccionado cuando interviene el ESC.
if info.ESC&&nominal>0,mem.longitudinal.e_int=integralAntes;end
info.nominal=nominal;info.deltaNominal=deltaNominal;info.capacidad=cap;
info.emergencia=activa;
mem.uAnterior=[f(:);delta];mem.primera=false;
end

function [f,delta,mem,info]=coordinarDemandas(est,nominal,delta,p,ayudas,mem,dt,pista)
% Peticiones ESC y conductor se suman ANTES de una única actuación del ABS.
if isempty(mem),mem=struct('ABS',[],'ESC',[]);end
if nominal>=0,f=nominal*p.drive_w;else,f=nominal*p.brake_w;end
info=struct('TC',false,'ABS',false,'ESC',false,'rRef',NaN,'beta',atan2(est.vy,est.vx), ...
 'momento',0,'seleccion',0,'frenoESC',zeros(1,4),'factorABS',ones(1,4),'direccionActiva',false,'frenoActivo',false,'viable',true,'betaRef',0,'momentoResidual',0);
if ayudas.TC && nominal>0
 [f(3:4),it]=controlTC(f(3:4),est.zControl,p,dt);f(3:4)=min(f(3:4));
 info.TC=any(it.limitadas);
end
if ayudas.ESC
 [delta,freno,mem.ESC,ie]=controlESC(est,delta,f,p,mem.ESC,dt,pista);
 info.direccionActiva=ie.direccionActiva;info.frenoActivo=any(freno>0);info.viable=ie.viable;info.betaRef=ie.betaRef;info.momentoResidual=ie.momentoResidual;
 info.ESC=ie.activo;info.rRef=ie.rRef;info.momento=ie.momentoSolicitado;
 info.seleccion=ie.rueda;info.frenoESC=freno;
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
end

function [capacidad,mem]=estimarCapacidadControl(est,uAnterior,p,mem,dt)
% Predicción para ABS/TC. Solo recibe estimaciones, órdenes conocidas y p.
% No estima mu a partir de datos ni observa las memorias verdaderas de planta.
% Emplea mu nominal y un modelo interno de recuperación/bloqueo del frenado.
% mem contiene únicamente su propia eta_brake y su propio modo de bloqueo.
% Una proyección de cargas no negativas evita interpretar ruido como contacto
% físico negativo; capacidad.cargas_proyectadas hace visible esa intervención.
if nargin<4 || isempty(mem),mem=struct('eta_brake',ones(1,4),'bloqueo',false(1,4));end
validateattributes(dt,{'numeric'},{'real','finite','scalar','nonnegative'});
validateattributes(uAnterior,{'numeric'},{'real','finite','vector','numel',5});
validateattributes([est.ax est.ay est.vx est.vy est.r],{'numeric'},{'real','finite','numel',5});
dX=p.m*est.ax*p.hcg/p.L;
dD=p.kRoll*p.m*est.ay*p.hcg/p.td;
dT=(1-p.kRoll)*p.m*est.ay*p.hcg/p.tt;
variacion=[-dX/2 -dX/2 dX/2 dX/2]+[-dD dD -dT dT];
cargas=p.Fzw0+variacion;
proyectadas=any(cargas<0);
escala=1;
if proyectadas
    negativas=variacion<0;
    escala=min([1 p.Fzw0(negativas)./(-variacion(negativas))])*(1-1e-12);
    cargas=p.Fzw0+escala*variacion;
end
pico=p.muw.*cargas;
fuerzas=uAnterior(1:4).';
if sum(fuerzas)>=0
    % El modelo elegido reinicia esas memorias en tracción/rodadura.
    mem.eta_brake=ones(1,4);mem.bloqueo=false(1,4);
else
    demanda=max(0,-fuerzas);ratio=demanda./max(pico,eps);
    mem.bloqueo(ratio>p.brake_lock_on)=true;
    mem.bloqueo(ratio<p.brake_lock_off)=false;
    suelto=demanda==0;mem.bloqueo(suelto)=false;
    delta=uAnterior(5); % Orden conocida de respaldo si falta medida.
    if isfield(est,'hay_direccion')&&est.hay_direccion&&isfinite(est.delta),delta=est.delta;end
    dw=angulosAckermann(delta,p);
    vx=est.vx-est.r*p.yw;vy=est.vy+est.r*p.xw;
    vxLocal=vx.*cos(dw)+vy.*sin(dw);
    objetivo=ones(1,4);
    perdida=p.brake_slide_ratio+(1-p.brake_slide_ratio)*exp(-abs(vxLocal)/p.v_brake_slide);
    objetivo(mem.bloqueo)=perdida(mem.bloqueo);
    tau=p.tau_brake_rec*ones(1,4);tau(mem.bloqueo)=p.tau_brake_loss;tau(suelto)=p.tau_brake_release;
    mem.eta_brake=mem.eta_brake+(1-exp(-dt./tau)).*(objetivo-mem.eta_brake);
    mem.eta_brake=max(p.brake_slide_ratio,min(1,mem.eta_brake));
end
capacidad=struct('Fzw',cargas,'Fmax_peak_w',pico,'eta_brake',mem.eta_brake, ...
    'Fmax_w',pico.*mem.eta_brake,'bloqueo_predicho',mem.bloqueo, ...
    'ax_cargas',escala*est.ax,'ay_cargas',escala*est.ay, ...
    'cargas_proyectadas',proyectadas,'origen','Modelo interno con señales estimadas');
end

function zControl=adaptarEntradaControl(est,capacidad)
% Adaptación EXTERNA al contrato numérico de los controladores existentes.
% No recibe el estado z ni la telemetría real de la planta.
% Solo 7:8 (aceleraciones para cargas) y 13:16 (memoria propia de freno)
% son leídos por ABS/TC. El resto mantiene la forma de la interfaz antigua.
% 9:12 son posiciones reservadas a 1; NO se estima eta_slip de la planta.
% 17:20 son indicadores PREDICHOS por el modelo del control, no sensores.
% El vector es una adaptación de interfaz, no un estado físico reconstruido.
zControl=[est.X;est.Y;est.psi;est.vx;est.vy;est.r; ...
    capacidad.ax_cargas;capacidad.ay_cargas;ones(4,1); ...
    capacidad.eta_brake(:);double(capacidad.bloqueo_predicho(:))];
validateattributes(zControl,{'numeric'},{'real','finite','vector','numel',20});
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
