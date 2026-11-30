p = struct();
p.m = 230; % mass in kg
p.g = 9.81; % gravitational acceleration
p.rho = 1.225; % air density
p.Cd = 1.0; % aerodynamics
p.Af = 1.1; % frontal area
p.fr = 0.022;
p.Fx_trac_max = 2500; % maximum driving force
p.Fx_fren_max = 5000; % maximum braking force
p.theta = 0; %rad

% Longitudinal-dynamics integration
z0 = [0;0]; % vehicle state vector [x,v_x]

function z_next = pasoLongitudinal(z, u, p, dt)
    Fx=u;
    v_x=z(2);

    % resistance forces
    Ra = 0.5*p.rho*p.Cd*p.Af*v_x^2; % aerodynamic resistance
    Rr = p.fr*p.m*p.g*cos(p.theta); % rolling resistance
    Rg = p.m*p.g*sin(p.theta); % gravitational resistance

    % acceleration
    ax = (Fx - Ra - sign(v_x)*Rr - Rg)/p.m;
   
    % speed
    vx_next = max(v_x + ax*dt,0); % speed at the next time instant
    x_next = z(1)+v_x*dt;
    z_next = z;
    z_next(1) = x_next;
    z_next(2) = vx_next;
end

% PI speed controller
ctrl.v_cru = 25; % target cruise speed [m/s]
ctrl.x_fren = 78; % distance at which braking is requested [m]
ctrl.Kp = 800; % proportional gain
ctrl.Ki = 200; % integral gain

function [Fx,e_int] = controlLongitudinal(v_ref, v_x, e_int, dt, ctrl, p)
    e = v_ref - v_x;
    % integral of the error
    e_int = e_int + e*dt;
    Fx = ctrl.Kp*e+ctrl.Ki*e_int;

    % controller saturation limit
    Fx = min(max(Fx,  -p.Fx_fren_max), p.Fx_trac_max);
end

p.x_meta = 75;     % timing line [m]
p.x_box  = 100;    % end of braking box [m]

%% ACCELERATION AND BRAKING TEST SIMULATOR [DO NOT MODIFY]
function [hist, t_evento] = simularE1(z0, p, ctrl, dt, Tmax)
    N = round(Tmax/dt);
    z = z0;
    hist.t  = zeros(1,N); hist.X  = zeros(1,N); hist.vx = zeros(1,N);
    hist.Fx = zeros(1,N); hist.vr = zeros(1,N);
    e_int = 0;  cruzada = false;  t_evento = NaN;  k_fin = N;
    for k = 1:N
        t = (k-1)*dt;
        if z(1) < ctrl.x_fren,  v_ref = ctrl.v_cru;  else,  v_ref = 0;  end
        [Fx, e_int] = controlLongitudinal(v_ref, z(2), e_int, dt, ctrl, p);
        z = pasoLongitudinal(z, Fx, p, dt);   % input u = [Fx; delta]; delta = 0 in L1
        hist.t(k)=t; hist.X(k)=z(1); hist.vx(k)=z(2); hist.Fx(k)=Fx; hist.vr(k)=v_ref;
        if ~cruzada && z(1) >= p.x_meta,  cruzada = true;  t_evento = t;  end
        if cruzada && z(2) <= 0.05,  k_fin = k;  break;  end
    end
    f = 1:k_fin;
    hist.t=hist.t(f); hist.x=hist.X(f); hist.vx=hist.vx(f);
    hist.Fx=hist.Fx(f); hist.vr=hist.vr(f);
end

dt   = 0.005;
Tmax = 20; 

[hist, t_evento] = simularE1(z0, p, ctrl, dt, Tmax);

fprintf('E1 — crosses %.0f m at t = %.2f s\n', p.x_meta, t_evento);
fprintf('     stops at X = %.1f m (t = %.2f s)\n', hist.x(end), hist.t(end));
fprintf('     v_max = %.1f m/s = %.0f km/h\n', max(hist.vx), max(hist.vx)*3.6);
figure('Name','L1 · E1 — results','Color','w');
subplot(3,1,1);
  plot(hist.t, hist.vx*3.6,'b', hist.t, hist.vr*3.6,'r--','LineWidth',1.2);
  ylabel('v_x [km/h]'); grid on; legend('v_x','v_{ref}','Location','best');
  title('Longitudinal dynamics — E1 acceleration event');
subplot(3,1,2);
  plot(hist.t, hist.x,'k','LineWidth',1.2); yline(p.x_meta,'--');
  ylabel('X [m]'); grid on;
subplot(3,1,3);
  plot(hist.t, hist.Fx,'m','LineWidth',1.2);
  ylabel('F_x [N]'); xlabel('t [s]'); grid on;