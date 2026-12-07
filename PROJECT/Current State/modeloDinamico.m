function [z_next,tele]=modeloDinamico(z,u,p,dt)
% Variante elegida: Pacejka solo en tracción trasera; frenado histórico.
% Estado de 24 elementos para compatibilidad con la V1.
% u=[FxTotal;delta] o [FxDI;FxDD;FxTI;FxTD;delta].
% Lateral de la rama de tracción: rigidez y círculo de la V1, sin Pacejka
% lateral ni ponderadores combinados de la V2.
% Frenado de 20 estados: bloqueo con rozamiento opuesto al deslizamiento local.
% Las omega durante frenada son valores cinemáticos de diagnóstico, no una
% regulación física de deslizamiento de ABS. Es una formulación híbrida.
validateattributes(z,{'numeric'},{'real','finite','vector','numel',24});
validateattributes(u,{'numeric'},{'real','finite','vector'});
validateattributes(dt,{'numeric'},{'real','finite','scalar','positive'});
z=z(:);u=u(:);
if numel(u)==2
    total=u(1);delta=u(2);
    if total>=0,fuerzas=total*p.drive_w;else,fuerzas=total*p.brake_w;end
elseif numel(u)==5
    fuerzas=u(1:4).';delta=u(5);total=sum(fuerzas);
else
    error('SoloTraccion:EntradaInvalida','u debe contener 2 o 5 elementos.');
end
mixto=any(fuerzas>0)&&any(fuerzas<0);
if mixto
    assert(all(fuerzas(1:2)<=0),'La tracción solo se aplica detrás.');
    [z_next,tele]=pasoTraccion(z,[fuerzas(:);delta],p,dt);
    tele.modelo='Tracción Pacejka y frenado histórico por rueda';
    tele.omega_dinamica=[false false fuerzas(3:4)>0];
elseif total>=0
    assert(all(fuerzas(1:2)==0),'La tracción debe aplicarse a las ruedas traseras.');
    [z_next,tele]=pasoTraccion(z,[fuerzas(:);delta],p,dt);
    tele.modelo='Pacejka en tracción trasera';
    tele.omega_dinamica=[false false true true];
else
    pFreno=p;pFreno.brake_w=fuerzas/total;
    [siguiente,tele]=pasoFrenadoAnterior(z(1:20),[total;delta],pFreno,dt);
    vxw=siguiente(4)-siguiente(6)*p.yw;
    vyw=siguiente(5)+siguiente(6)*p.xw;dw=angulosAckermann(delta,p);
    vxLocal=vxw.*cos(dw)+vyw.*sin(dw);
    omega=max(0,vxLocal)/p.pacejka.radio;
    omega(logical(siguiente(17:20).'))=0;
    z_next=[siguiente;omega(:)];
    tele.omega=omega;tele.kappa=nan(1,4);
    tele.potenciaMotor=0;
    tele.potenciaDisipada=NaN; % El modelo histórico no calcula esta magnitud.
    tele.escalaPotencia=1;tele.Fxw_sol=fuerzas;
    tele.modelo='Frenado histórico con eta_brake';
    tele.omega_dinamica=false(1,4);
end
tele.delta_equivalente=delta;
tele.delta_w=angulosAckermann(delta,p);
end

function [z_next,tele]=pasoTraccion(z,u,p,dt)
% Nueva dinámica longitudinal Pacejka con cuatro estados de giro de rueda.
% Interfaz: z (24), u, p, dt -> z_next (24), tele.
% u=[FxTotal;delta] mantiene el reparto nominal; alternativamente
% u=[FxDI;FxDD;FxTI;FxTD;delta] aplica las cuatro demandas independientes.
% Una demanda [N] se convierte en par aplicado mediante T=R*FxSolicitada.
% Motor limitado en potencia; el par de frenado no invierte las ruedas.
% Lateral: rigidez original, saturada por la capacidad restante del círculo.
% No es un ajuste completo de Pacejka combinado ni un modelo de suspensión.
% Desaparecen las pérdidas empíricas eta_slip y eta_brake de esta versión.
validateattributes(z,{'numeric'},{'real','finite','vector','numel',24});
validateattributes(u,{'numeric'},{'real','finite','vector'});
validateattributes(dt,{'numeric'},{'real','finite','scalar','positive'});
z=z(:);u=u(:);
if numel(u)==2
    delta=u(2);
    if u(1)>=0,solicitadas=u(1)*p.drive_w;else,solicitadas=u(1)*p.brake_w;end
elseif numel(u)==5
    solicitadas=u(1:4).';delta=u(5);
else
    error('Pacejka:EntradaInvalida','u debe contener 2 o 5 elementos.');
end
R=p.pacejka.radio;I=p.pacejka.inercia;
n=ceil(dt/p.pacejka.pasoMaximo);h=dt/n;
FxAcum=zeros(1,4);FyAcum=FxAcum;FzAcum=FxAcum;
potenciaAcum=0;calorAcum=0;axAcum=0;ayAcum=0;
for sub=1:n
    vx=z(4);vy=z(5);r=z(6);omega=z(21:24).';
    dw=angulosAckermann(delta,p);
    vxw=vx-r*p.yw;vyw=vy+r*p.xw;
    vxLocal=vxw.*cos(dw)+vyw.*sin(dw);
    vyLocal=-vxw.*sin(dw)+vyw.*cos(dw);
    dLong=p.m*z(7)*p.hcg/p.L;
    dDel=p.kRoll*p.m*z(8)*p.hcg/p.td;
    dTras=(1-p.kRoll)*p.m*z(8)*p.hcg/p.tt;
    Fz=p.Fzw0+[-dLong/2 -dLong/2 dLong/2 dLong/2]+[-dDel dDel -dTras dTras];
    if any(Fz<0)||any(~isfinite(Fz))
        error('Pacejka:CargaInvalida','Carga vertical negativa: se ha salido del alcance del modelo plano.');
    end
    capacidad=p.muw.*Fz;
    kappa=(R*omega-vxLocal)./max(abs(vxLocal),p.pacejka.velocidadRegularizacion);
    % Pacejka se aplica únicamente al contacto de las ruedas motrices.
    Fx=zeros(1,4);
    Fx(3:4)=fuerzaTractoraPacejka(kappa(3:4),Fz(3:4),p.muw(3:4),p);
    % El ángulo se calcula en el sistema de rueda: no sumar delta otra vez.
    alpha=-atan2(vyLocal,max(abs(vxLocal),p.pacejka.velocidadRegularizacion));
    rigidez=p.Caw.*(Fz./p.Fzw0).^p.nCa;
    FyPura=rigidez.*alpha;
    capacidadLateral=sqrt(max(capacidad.^2-Fx.^2,0));
    Fy=capacidadLateral.*tanh(FyPura./max(capacidadLateral,eps));
    bloqueo=(omega<.05)&(solicitadas<0)&(vxLocal>.5);
    % Rama mixta: conserva la ley histórica en cada rueda frenada.
    mixto=any(solicitadas>0)&&any(solicitadas<0);
    frenadas=solicitadas<0;
    deltaFuerza=dw;
    if mixto
        demandaFreno=min(solicitadas,0);totalFreno=sum(demandaFreno);
        pFreno=p;pFreno.brake_w=demandaFreno/totalFreno;
        [estadoFreno,teleFreno]=pasoFrenadoAnterior(z(1:20),[totalFreno;delta],pFreno,h);
        Fx(frenadas)=teleFreno.Fxw(frenadas);
        Fy(frenadas)=teleFreno.Fyw(frenadas);
        bloqueo=teleFreno.bloqueo_w;
        deltaFuerza(frenadas)=teleFreno.delta_fuerza_w(frenadas);
        z(9:20)=estadoFreno(9:20);
    end
    parMotor=R*max(solicitadas,0);
    potenciaSolicitada=sum(parMotor.*omega);
    escalaPotencia=1;
    if potenciaSolicitada>p.pacejka.potenciaMaxima
        escalaPotencia=p.pacejka.potenciaMaxima/potenciaSolicitada;
    end
    parMotor=parMotor*escalaPotencia;
    parFreno=R*max(-solicitadas,0);
    omegaNext=max(0,omega+h*(parMotor-parFreno-R*Fx)/I);
    % Delanteras libres: rodadura cinemática, sin Pacejka longitudinal.
    omegaNext(1:2)=max(0,vxLocal(1:2))/R;
    if mixto
        % Omega de frenada mantiene el diagnóstico cinemático histórico.
        omegaNext(frenadas)=max(0,vxLocal(frenadas))/R;
        omegaNext(bloqueo)=0;
    end
    FxChasis=Fx.*cos(deltaFuerza)-Fy.*sin(deltaFuerza);
    FyChasis=Fx.*sin(deltaFuerza)+Fy.*cos(deltaFuerza);
    ax=(sum(FxChasis)-.5*p.rho*p.Cd*p.Af*vx*abs(vx)-sign(vx)*p.fr*p.m*p.g*cos(p.theta)-p.m*p.g*sin(p.theta))/p.m;
    ay=sum(FyChasis)/p.m;
    dr=sum(p.xw.*FyChasis-p.yw.*FxChasis)/p.Iz;
    psi=z(3);
    z(1:6)=z(1:6)+h*[vx*cos(psi)-vy*sin(psi);vx*sin(psi)+vy*cos(psi);r;ax+vy*r;ay-vx*r;dr];
    z(4)=max(z(4),0);z(7:8)=[ax;ay];z(21:24)=omegaNext(:);
    FxAcum=FxAcum+Fx;FyAcum=FyAcum+Fy;FzAcum=FzAcum+Fz;
    potenciaAcum=potenciaAcum+sum(parMotor.*omega);
    calorAcum=calorAcum+sum(Fx.*(R*omega-vxLocal)-Fy.*vyLocal);
    axAcum=axAcum+ax;ayAcum=ayAcum+ay;
end
if ~mixto,z(9:16)=1;end
z(17:20)=double(bloqueo(:));z_next=z;
tele=struct('Fxw',FxAcum/n,'Fyw',FyAcum/n,'Fzw',FzAcum/n, ...
    'Fmax_w',p.muw.*FzAcum/n,'Fmax_peak_w',p.muw.*FzAcum/n, ...
    'kappa',kappa,'omega',z(21:24).','alpha_w',alpha, ...
    'bloqueo_w',bloqueo,'ax',axAcum/n,'ay',ayAcum/n, ...
    'potenciaMotor',potenciaAcum/n,'potenciaDisipada',calorAcum/n, ...
    'escalaPotencia',escalaPotencia,'Fxw_sol',solicitadas);
if mixto
 tele.Fmax_w(frenadas)=teleFreno.Fmax_w(frenadas);
 tele.eta_brake=z(13:16).';tele.eta_slip=z(9:12).';
end
end

function [z_next, tele] = pasoFrenadoAnterior(z, u, p, dt)
    % Complete state (20x1), wheel order DI, DD, TI, TD:
    % 1:6   X, Y, psi, vx, vy, r (motion)
    % 7:8   previous ax, ay (quasi-static transfer)
    % 9:12  eta_slip (lateral adhesion memory)
    % 13:16 eta_brake (braking-capacity memory)
    % 17:20 bloqueo_w (discrete mode, 0 or 1)
    if ~isvector(z) || numel(z) ~= 20
        error('pasoDinamico:EstadoInvalido', 'The dynamic state requires 20 components; initialize its memory.');
    end
    z = z(:);
    ax_prev = z(7);
    ay_prev = z(8);
    eta_prev = z(9:12).';
    eta_brake_prev = z(13:16).';
    bloqueo_prev = logical(z(17:20).');
    Fx = u(1);
    delta = u(2);
    X = z(1); 
    Y = z(2);
    psi = z(3);
    vx = z(4);
    vy = z(5);
    r = z(6);
    L = p.ld + p.lt;
    xw = p.xw;
    yw = p.yw;


    % vx_c = max(vx, 1.0); % corrected speed to avoid division by zero,
    % disabled now that the model uses atan2

    
    %% 1. Individual wheel kinematics

    delta_w = angulosAckermann(delta,p);

    % Wheel-centre velocities in chassis coordinates
    vxw = vx - r .* p.yw;
    vyw = vy + r .* p.xw;

    % Velocities projected into individual wheel coordinates
    vxw_local =  vxw .* cos(delta_w) + vyw .* sin(delta_w);
    vyw_local = -vxw .* sin(delta_w) + vyw .* cos(delta_w);

    % Individual slip angles
    % La velocidad local ya contiene el giro de cada rueda. No restarlo dos veces.
    alpha_w = -atan2(vyw_local, vxw_local);

    %% Define adhesion limits
    % Longitudinal transfer between axles
    dFzx = p.m*ax_prev*p.hcg/p.L;

    % Lateral transfer within each axle
    dFzyd = p.kRoll*p.m*ay_prev*p.hcg/p.td;
    dFzyt = (1-p.kRoll)*p.m*ay_prev*p.hcg/p.tt;

    % Order: DI, DD, TI, TD
    Fzw = p.Fzw0 + [-dFzx/2, -dFzx/2, dFzx/2, dFzx/2] + [-dFzyd, dFzyd, -dFzyt,dFzyt];
    % Longitudinal grip
    % Lateral forces per wheel
    Caw = p.Caw .* (Fzw ./ p.Fzw0).^p.nCa;
    Fyw = Caw .* alpha_w;

    % Longitudinal driving-force allocation per wheel
    if Fx >= 0
        Fxw_sol = Fx .* p.drive_w;
    else
        Fxw_sol = Fx .* p.brake_w;
    end

    %% Normal braking and approximate locking with memory
    Fmax_peak_w = p.muw .* Fzw;
    demanda_freno_w = max(0,-Fxw_sol);
    ratio_freno_w = demanda_freno_w ./ max(Fmax_peak_w,eps);
    s_brake_w = max(0,ratio_freno_w-1);

    % Hysteresis relative to the NOMINAL limit, not the reduced limit.
    bloqueo_w = logical(bloqueo_prev);
    bloqueo_w(ratio_freno_w > p.brake_lock_on) = true;
    bloqueo_w(ratio_freno_w < p.brake_lock_off) = false;
    freno_suelto_w = (demanda_freno_w == 0);
    bloqueo_w(freno_suelto_w) = false;

    % Bloqueo aproximado: el contacto desliza sin rodadura.
    % Capacity approaches mu_base at low v and mu_min at high v.
    % Rueda bloqueada: el contacto desliza en dos dimensiones, también con vx=0.
    rapidez_deslizamiento_w = hypot(vxw,vyw);
    eta_bloq_vel = p.brake_slide_ratio + (1-p.brake_slide_ratio).*exp(-rapidez_deslizamiento_w/p.v_brake_slide);
    eta_brake_obj = ones(1,4);
    eta_brake_obj(bloqueo_w) = eta_bloq_vel(bloqueo_w);

    eta_brake = eta_brake_prev;
    for i = 1:4
        if freno_suelto_w(i)
            tau = p.tau_brake_release;
        elseif bloqueo_w(i)
            tau = p.tau_brake_loss;
        else
            tau = p.tau_brake_rec;
        end
        factor = 1-exp(-dt/tau);
        eta_brake(i) = eta_brake_prev(i) + factor*(eta_brake_obj(i)-eta_brake_prev(i));
    end
    eta_brake = max(p.brake_slide_ratio,min(1,eta_brake));

%% Friction circle with effective capacity

% The loss modifies the combined Fx/Fy limit only once.
Fmax_w = eta_brake .* Fmax_peak_w;

% Extension of the existing lock mode (simplified model):
% unit longitudinal factor: preserves the calculated mu_eff*Fz limit.
% El factor lateral anula solo la demanda elástica; después se calcula el rozamiento.
factor_x_bloqueo = ones(1,4);
factor_y_bloqueo = double(~bloqueo_w);
Fyw = factor_y_bloqueo .* Fyw;

Fres_w = hypot(Fxw_sol,Fyw);
lambda_w = min(ones(1,4), ...
    Fmax_w ./ max(Fres_w,eps));

Fxw = lambda_w .* Fxw_sol;
Fyw = lambda_w .* Fyw;

    
    %% Progressive lateral adhesion loss and recovery

    % Excess longitudinal demand relative to adhesion
    s_w = max(0, abs(Fxw_sol) ./ max(Fmax_w,eps) - 1);

    % Target lateral-capacity factor
    eta_obj = ones(1,4);

    % Additional loss is only triggered during driving
    if Fx > 0
        eta_obj(3:4) = 1 ./ (1 + p.Kslip .* s_w(3:4));
    end

    % Adhesion state inherited from the previous step
    eta_slip = eta_prev;

    % Rear-wheel time update
    for i = 3:4

        % Rapid loss or slow recovery
        if eta_obj(i) < eta_prev(i)
            tau = p.tau_slip_loss;
        else
            tau = p.tau_slip_rec;
        end

        % Stable exponential integration
        factor = 1 - exp(-dt/tau);

        eta_slip(i) = eta_prev(i) + factor * (eta_obj(i) - eta_prev(i));

    end

    % Bound the factor to its physically defined interval
    eta_slip = max(0,min(1,eta_slip));

    % Rear lateral-force reduction
    Fyw(3:4) = eta_slip(3:4) .* Fyw(3:4);

    % Fuera del bloqueo se conserva la transformación de fuerzas original.
    delta_fuerza_w = delta_w;
    Fxw_chasis = Fxw .* cos(delta_fuerza_w) - Fyw .* sin(delta_fuerza_w);
    Fyw_chasis = Fxw .* sin(delta_fuerza_w) + Fyw .* cos(delta_fuerza_w);
    % Bloqueo: sin fuerza elástica de guiado; sí rozamiento contra la velocidad
    % real de cada contacto. Se conserva un único presupuesto mu_eff*Fz.
    % La regularización existente evita singularidad y oscilación al detenerse.
    if any(bloqueo_w)
        magnitud_bloqueo = min(demanda_freno_w,Fmax_w);
        denominador = max(rapidez_deslizamiento_w,p.pacejka.velocidadRegularizacion);
        Fxw_chasis(bloqueo_w) = -magnitud_bloqueo(bloqueo_w).*vxw(bloqueo_w)./denominador(bloqueo_w);
        Fyw_chasis(bloqueo_w) = -magnitud_bloqueo(bloqueo_w).*vyw(bloqueo_w)./denominador(bloqueo_w);
        % La telemetría y la rama mixta reciben componentes en ejes de rueda.
        Fxw(bloqueo_w) = Fxw_chasis(bloqueo_w).*cos(delta_w(bloqueo_w)) + Fyw_chasis(bloqueo_w).*sin(delta_w(bloqueo_w));
        Fyw(bloqueo_w) = -Fxw_chasis(bloqueo_w).*sin(delta_w(bloqueo_w)) + Fyw_chasis(bloqueo_w).*cos(delta_w(bloqueo_w));
    end

    % Resultant forces and moment
    SumFx = sum(Fxw_chasis); % Total longitudinal force
    SumFy = sum(Fyw_chasis); % Total lateral force
    SumMz = sum(p.xw .* Fyw_chasis - p.yw .* Fxw_chasis); % Yaw moment about the CG

    % Telemetry: current-step data without changing forces or dynamics
    tele.alpha_w = alpha_w;
    tele.delta_equivalente = delta;
    tele.delta_w = delta_w;
    tele.Fxw = Fxw;
    tele.Fyw = Fyw;
    tele.Fzw = Fzw;
    tele.Caw = Caw;
    tele.Mzw = p.xw .* Fyw_chasis - p.yw .* Fxw_chasis;
    tele.Mz_long = sum(p.xw .* (Fxw .* sin(delta_fuerza_w)) - p.yw .* (Fxw .* cos(delta_fuerza_w)));
    tele.Mz_lat = SumMz - tele.Mz_long;
    tele.lambda_w = lambda_w;
    tele.Fmax_w = Fmax_w;
    tele.s_w = s_w;
    tele.eta_slip = eta_slip;
    tele.eta_obj = eta_obj;
    tele.Fmax_peak_w = Fmax_peak_w;
    tele.s_brake_w = s_brake_w;
    tele.eta_brake = eta_brake;
    tele.eta_brake_obj = eta_brake_obj;
    tele.bloqueo_w = bloqueo_w;
    tele.mu_eff_w = p.muw .* eta_brake;
    tele.factor_x_bloqueo = factor_x_bloqueo;
    tele.factor_y_bloqueo = factor_y_bloqueo;
    tele.delta_fuerza_w = delta_fuerza_w;
    tele.Fxw_chasis = Fxw_chasis;
    tele.Fyw_chasis = Fyw_chasis;

    % Longitudinal dynamics (P1)
    Ra = 0.5*p.rho*p.Cd*p.Af*vx^2; 
    Rr = p.fr*p.m*p.g*cos(p.theta);
    Rg = p.m*p.g*sin(p.theta);
    
    % equations of motion
    ax_fis = (SumFx - Ra - sign(vx)*Rr - Rg)/p.m;
    ay_fis = SumFy/p.m;
    ax  = ax_fis + vy*r; % retain centripetal coupling
    ay = ay_fis - vx*r; 
    dr = SumMz/p.Iz;   
    tele.ax = ax_fis;
    tele.ay = ay_fis;

    vx_next = max(vx + ax*dt,0);
    vy_next = vy + ay*dt; 
    r_next = r + dr*dt;
    X_next = X + (vx*cos(psi)-vy*sin(psi))*dt;
    Y_next = Y + (vx*sin(psi)+vy*cos(psi))*dt;
    psi_next = psi + r*dt; 

    z_next = [X_next; Y_next; psi_next; vx_next; vy_next; r_next; ...
        ax_fis; ay_fis; eta_slip(:); eta_brake(:); double(bloqueo_w(:))]; 
end

function fuerza=fuerzaTractoraPacejka(deslizamiento,carga,mu,p)
% Magic Formula longitudinal pura. Deslizamiento con signo, sin recortarlo
% a [-1,1]: durante tracción la definición (R*omega-v)/max(|v|,v0) supera 1.
% No hay multiplicadores eta_slip ni eta_brake sobre esta fuerza.
q=p.pacejka.B.*deslizamiento;
fuerza=mu.*carga.*sin(p.pacejka.C.*atan(q-p.pacejka.E.*(q-atan(q))));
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
