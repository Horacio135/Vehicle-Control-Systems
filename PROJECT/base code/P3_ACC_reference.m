% [Fx, mem] = controlLongitudinal(est, ref, p, mem)

p = struct(); 

p.m    = 230;      % mass [kg]
p.g    = 9.81;     % gravity [m/s^2]
p.rho  = 1.225;    % air density [kg/m^3]
p.Cd   = 1.0;      % aerodynamic coefficient
p.Af   = 1.1;      % frontal area [m^2]
p.fr  = 0.022;    % rolling-resistance coefficient
p.Fx_drive_max = 2500;   % maximum driving force [N]
p.Fx_brake_max = 5000;   % maximum braking force [N]
p.theta        = 0;      % road inclination [rad]

% adhesion per axle
p.mu_t = 1.5; 
p.mu_d = 0.95*p.mu_t; 

% vehicle lateral dynamics
p.ld = 0.765; % CG to front axle [m]
p.lt = 0.765; % CG to rear axle [m]
p.Iz = 130; % yaw inertia [kg*m^2]
p.Cad = 35000; % front cornering stiffness [N/rad]
p.Cat = 50000; % rear cornering stiffness [N/rad]

% ACC law
p.d0 = 6; % minimum stopping gap [m]
p.h = 1.5; % time-headway threshold [s]
p.Kv = 1.5; % speed-mode gain
p.Kg = 0.4; % gap-mode gain
p.Kd = 1,0; % derivative gain on relative speed
p.jerk_max = 30; % acceleration-rate limit (jerk; reduce jolts and improve comfort)

% simulation-specific parameters
p.v_set = 25; % desired cruise speed [m/s]
p.dt = 0.002; % simulation time step
esc.lead_X0 = 30; % initial lead-vehicle position
esc.Tmax = 22; % maximum simulation time


function z_next = pasoDinamico(z, u, p, dt)
    Fx = u(1);
    delta = u(2);
    X = z(1); Y =z(2); psi = z(3);
    vx = z(4); vy = z(5); r = z(6);
    L = p.ld + p.lt;
    vx_c = max(vx, 1.0); % corrected speed to avoid division by zero in slip angles
    
    % slip angles and lateral forces
    alpha_d = delta - (vy + p.ld*r)/vx_c;
    alpha_t = - (vy - p.lt*r)/vx_c;
    Fyd = p.Cad*alpha_d; % linear tyre model
    Fyt = p.Cat*alpha_t; % linear tyre model

    % Adhesion limit (mu*Fz budget per axle)
    Fzd = p.m*p.g*p.lt/L;  
    Fzt = p.m*p.g*p.ld/L;
    % Front-axle saturation
    Fyd = max(min(Fyd, p.mu_d*Fzd), -p.mu_d*Fzd); 
    % Rear-axle saturation
    Fyt = max(min(Fyt, p.mu_t*Fzt), -p.mu_t*Fzt);
    % Longitudinal grip
    Fx_max = p.mu_d*Fzd + p.mu_t*Fzt;
    Fx = max(min(Fx, Fx_max), - Fx_max);

    % Longitudinal dynamics
    Ra = 0.5*p.rho*p.Cd*p.Af*vx^2;      % aerodynamic resistance
    Rr  = p.fr*p.m*p.g*cos(p.theta);    % rolling resistance opposing travel
    Rg = p.m*p.g*sin(p.theta);          % gravity

    % Equations of motion (chassis CG)
    ax_l    = (Fx - Ra - sign(vx)*Rr- Rg) / p.m; % longitudinal equation of motion (P1)
    ax = ax_l + vy*r; % P1 plus centripetal coupling from turning the velocity vector
    ay = (Fyd + Fyt)/p.m - vx*r; 
    dr  = (p.ld*Fyd - p.lt*Fyt)/p.Iz;

    % Integration and global kinematics
    vx_next  = max(vx + ax*dt, 0);
    vy_next  = vy + ay*dt;
    r_next   = r  + dr*dt;
    X_next   = X + (vx*cos(psi) - vy*sin(psi))*dt;
    Y_next   = Y + (vx*sin(psi) + vy*cos(psi))*dt;
    psi_next = psi + r*dt;
    z_next = [X_next; Y_next; psi_next; vx_next; vy_next; r_next];
end

function [Fx,mem] = controlLongitudinal(est,ref,p,mem)
    vx= est.vx;

    % control law
    d_des = p.d0 + p.h*vx; % desired gap
    e_gap = (ref.lead_X - est.X) - d_des; % inter-vehicle gap error
        
        % SPEED MODE
    a_vel = p.Kv*(ref.v_set - vx); % simple proportional controller

        % GAP MODE
    a_gap = p.Kg*e_gap + p.Kd*(ref.lead_vx - vx); % PD controller
        
        % MODE SELECTOR
    a_des = min(a_vel,a_gap); % select the more conservative acceleration

    % LOW-LEVEL CONTROL: acceleration to force

    % introduce feedforward control
    % feedforward control

    Fx = p.m*a_des + 0.5*p.rho*p.Cd*p.Af*vx^2 + sign(vx)*p.fr*p.m*p.g;

    % SATURATION
    Fx = min(max(Fx,-p.Fx_brake_max),p.Fx_drive_max); 

    % JERK / ACCELERATION-RATE LIMIT
    dFx = p.jerk_max*p.m*p.dt; 

    Fx = mem.Fx_prev + max(min(Fx - mem.Fx_prev, dFx), -dFx);
    mem.Fx_prev = Fx;

end

function hist = simularE4(z0, p, esc, dt)
    % Ego uses the P2 bicycle model at delta = 0, with a scripted lead vehicle.
    N = round(esc.Tmax/dt);  z = z0;
    Xl = esc.lead_X0; % lead-vehicle position
    mem.Fx_prev = 0; % controller memory
    hist.t=zeros(1,N); hist.vx=zeros(1,N); hist.vl=zeros(1,N);
    hist.Xe=zeros(1,N); hist.Xl=zeros(1,N); hist.gap=zeros(1,N);
    hist.d_des=zeros(1,N); hist.Fx=zeros(1,N);
    for k = 1:N
        t = (k-1)*dt;
        Vl = liderVel(t);  % lead-vehicle speed
        Xl = Xl + Vl*dt;   % integrate lead position

        % Simplification: the estimated state equals the true state
        est.X = z(1);  est.vx = z(4);

        ref.v_set = p.v_set;  ref.lead_X = Xl;  ref.lead_vx = Vl;

        [Fx, mem] = controlLongitudinal(est, ref, p, mem);

        z = pasoDinamico(z, [Fx;0], p, dt);   % delta = 0: straight line

        hist.t(k)=t; hist.vx(k)=z(4); hist.vl(k)=Vl;
        hist.Xe(k)=z(1); hist.Xl(k)=Xl; hist.gap(k)=Xl - z(1);
        hist.d_des(k)=p.d0 + p.h*z(4); hist.Fx(k)=Fx;
    end
end

function Vl = liderVel(t)
% Lead speed profile: accelerate, cruise, brake.
    v_cru = 18; % 65 km/s
    if t < 8
        Vl = min(v_cru, 2.5*t);            % accelerates
    elseif t < 14
        Vl = v_cru;                        % cruises
    else
        Vl = max(8, v_cru - 3*(t-14));     % brakes to 8 m/s (30 km/s)
    end
end

dt = p.dt;
z0 = [0; 0; 0; 0; 0; 0]; % initial state
% u: control variable [Fx; delta]
% z: vehicle state vector [X; Y; psi; vx; vy; r]
% X, Y = global CG position
% psi = heading / yaw angle
% vx, vy = chassis-frame velocities
% r = yaw rate

hist = simularE4(z0, p, esc, dt); 

% Safety metrics
gap_min = min(hist.gap);

fprintf('ACC — minimum gap: %.1f m (lead brakes at t=14 s)\n', gap_min);
if gap_min <= 0
    fprintf('  COLLISION! The ACC law does not maintain the gap.\n');
else
    fprintf('  no collision: gap stays greater than zero\n');
end
fprintf('  final ego speed: %.1f km/h | lead: %.1f km/h\n', ...
        hist.vx(end)*3.6, hist.vl(end)*3.6);
% plots
figure('Name','L3 · ACC','Color','w');
subplot(3,1,1);
  plot(hist.t, hist.vx*3.6,'b', hist.t, hist.vl*3.6,'r--', hist.t, p.v_set*3.6*ones(size(hist.t)),'k:','LineWidth',1.2);
  ylabel('v [km/h]'); grid on; legend('ego','líder','v_{set}','Location','best');
  title('Adaptive cruise control (ACC) — E4 event, longitudinal component');
subplot(3,1,2);
  plot(hist.t, hist.gap,'b', hist.t, hist.d_des,'m--','LineWidth',1.2);
  ylabel('distance [m]'); grid on; legend('actual gap','desired gap (d_0+h·v)','Location','best');
subplot(3,1,3);
  plot(hist.t, hist.Fx,'Color',[0 .5 0],'LineWidth',1.2);
  ylabel('F_x [N]'); xlabel('t [s]'); grid on;

