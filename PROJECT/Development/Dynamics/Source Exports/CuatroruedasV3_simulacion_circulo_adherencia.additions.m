% Aportaciones respecto al código común de P2.
% Fragmentos para revisión; reconstruir antes de ejecutar.

% --- Fragmento propio ---


% --- Fragmento propio ---

% Define the parameters needed to describe the vehicle's
% lateral dynamics here.

% --- Fragmento propio ---
p.lyd = 0.600; % [m] CG to front wheels, lateral distance
p.lyt = 0.600; % [m] CG to rear wheels, lateral distance
% Wheel coordinates relative to the CG
% Order: DI, DD, TI, TD
p.xw = [p.ld,p.ld,-p.lt,-p.lt];
p.yw = [p.lyd, -p.lyd, p.lyt, -p.lyt];

% --- Fragmento propio ---
p.Caw = [p.Cad/2, p.Cad/2, p.Cat/2, p.Cat/2];

% --- Fragmento propio ---
p.muw = [p.mu_d, p.mu_d, p.mu_t, p.mu_t];

% Longitudinal force allocation
p.drive_w = [0, 0, 0.5, 0.5];
p.brake_w = [0.3,0.3,0.2,0.2];



% Longitudinal and lateral dynamics integration

% u: control variable = [Fx; delta]
% z: vehicle state vector [X; Y; psi; vx; vy; r]
% X, Y = global CG position
% psi = heading / yaw angle
% vx, vy = chassis-frame velocities
% r = yaw rate


% --- Fragmento propio ---


% --- Fragmento propio ---

    % Longitudinal dynamics (P1)

% --- Fragmento propio ---

    %% Lateral dynamics [kinematic]

% --- Fragmento propio ---

    % transform to global coordinates

% --- Fragmento propio ---


% --- Fragmento propio ---


% --- Fragmento propio ---

function [z_next, tele] = pasoDinamico(z, u, p, dt)

% --- Fragmento propio ---
    xw = p.xw;
    yw = p.yw;


    % vx_c = max(vx, 1.0); % corrected speed to avoid division by zero,
    % disabled now that the model uses atan2

    % Local velocities of the four wheels
    vxw = vx - r.*yw;
    vyw = vy + r.*xw;

    % per-wheel slip angles and lateral forces
    delta_w = [delta, delta, 0, 0];
    alpha_w = delta_w - atan2(vyw,vxw);
    
    % Lateral forces per wheel
    Fyw = p.Caw.*alpha_w;

    %% Define adhesion limits

% --- Fragmento propio ---
    Fzw = [Fzd/2, Fzd/2, Fzt/2, Fzt/2]; % vertical force for each wheel DI, DD, TI, TD

    % Longitudinal grip
    % Longitudinal allocation per wheel

    if Fx >= 0
        Fxw = Fx .* p.drive_w;

% --- Fragmento propio ---
        Fxw = Fx .* p.brake_w;

% --- Fragmento propio ---

    % Per-wheel friction circle
    Fmax_w = p.muw .* Fzw; % Maximum force capacity per wheel
    Fres_w = hypot(Fxw,Fyw); % Magnitude of requested resultant force
    lambda_w = min(ones(1,4),Fmax_w ./ max(Fres_w,eps)); % Saturation factor

    % Effective forces
    Fxw = lambda_w .* Fxw;
    Fyw = lambda_w .* Fyw;

    % Chassis-frame components of lateral forces
    Fxw_chasis = Fxw .* cos(delta_w) - Fyw .* sin(delta_w);

    Fyw_chasis = Fxw .* sin(delta_w) + Fyw .* cos(delta_w);

    % Resultant forces and moment
    SumFx = sum(Fxw_chasis); % Total longitudinal force
    SumFy = sum(Fyw_chasis); % Total lateral force
    SumMz = sum(p.xw .* Fyw_chasis - p.yw .* Fxw_chasis); % Yaw moment about the CG

    % Telemetry: current-step data without changing forces or dynamics
    tele.alpha_w = alpha_w;
    tele.Fxw = Fxw;
    tele.Fyw = Fyw;
    tele.Fzw = Fzw;
    tele.Mzw = p.xw .* Fyw_chasis - p.yw .* Fxw_chasis;
    tele.Mz_long = sum(p.xw .* (Fxw .* sin(delta_w)) ...
                     - p.yw .* (Fxw .* cos(delta_w)));
    tele.Mz_lat = SumMz - tele.Mz_long;
    tele.lambda_w = lambda_w;
    tele.Fmax_w = Fmax_w;

    % Longitudinal dynamics (P1)

% --- Fragmento propio ---
    
    % equations of motion
    ax = (SumFx - Ra - sign(vx)*Rr - Rg)/p.m + vy*r; % retain centripetal coupling
    ay = SumFy/p.m - vx*r; 
    dr = SumMz/p.Iz;   
   

% --- Fragmento propio ---


% --- Fragmento propio ---


% PI speed controller with the same force saturation as P1

% --- Fragmento propio ---


% --- Fragmento propio ---


% --- Fragmento propio ---


%% SKIDPAD TEST SIMULATOR [DO NOT MODIFY]

% --- Fragmento propio ---


% --- Fragmento propio ---
    % New telemetry for the four-wheel dynamic model only
    es4R = strcmp(func2str(modelo), 'pasoDinamico');
    if es4R
        hist.alpha_w = zeros(N,4);
        hist.Fxw = zeros(N,4);
        hist.Fyw = zeros(N,4);
        hist.Fzw = zeros(N,4);
        hist.Mzw = zeros(N,4);
        hist.Mz_long = zeros(1,N);
        hist.Mz_lat = zeros(1,N);
        hist.lambda_w = zeros(N,4);
        hist.Fmax_w = zeros(N,4);

% --- Fragmento propio ---
        if es4R
            [z, tele] = modelo(z, u, p, dt);
            hist.alpha_w(k,:) = tele.alpha_w;
            hist.Fxw(k,:) = tele.Fxw;
            hist.Fyw(k,:) = tele.Fyw;
            hist.Fzw(k,:) = tele.Fzw;
            hist.Mzw(k,:) = tele.Mzw;
            hist.Mz_long(k) = tele.Mz_long;
            hist.Mz_lat(k) = tele.Mz_lat;
            hist.lambda_w(k,:) = tele.lambda_w;
            hist.Fmax_w(k,:) = tele.Fmax_w;

% --- Fragmento propio ---


% --- Fragmento propio ---


% --- Fragmento propio ---


% --- Fragmento propio ---


% --- Fragmento propio ---


% --- Fragmento propio ---


% --- Fragmento propio ---


% --- Fragmento propio ---


% --- Fragmento propio ---


% --- Fragmento propio ---

%% NEW FIGURE: four-wheel dynamic-model telemetry
% Wheel order: DI, DD, TI, TD. Original simulation is unchanged.
figure('Name','Four-wheel model - telemetry','Color','w');
nombres = {'DI','DD','TI','TD'};

subplot(2,2,1);
plot(histDin.t, rad2deg(histDin.alpha_w), 'LineWidth',1.1);
grid on; xlabel('t [s]'); ylabel('\alpha_i [deg]');
title('Individual slip angles'); legend(nombres,'Location','best');


% --- Fragmento propio ---
plot(histDin.t, histDin.Fxw, 'LineWidth',1.1);
grid on; xlabel('t [s]'); ylabel('F_{x,i} [N]');
title('Longitudinal forces per wheel'); legend(nombres,'Location','best');


% --- Fragmento propio ---
plot(histDin.t, histDin.Fyw, 'LineWidth',1.1);
grid on; xlabel('t [s]'); ylabel('F_{y,i} [N]');
title('Lateral forces per wheel'); legend(nombres,'Location','best');


% --- Fragmento propio ---
plot(histDin.t, histDin.Mz_long, 'b', ...
     histDin.t, histDin.Mz_lat, 'r', ...
     histDin.t, histDin.Mz_long + histDin.Mz_lat, 'k--', 'LineWidth',1.1);
grid on; xlabel('t [s]'); ylabel('M_z [N m]');
title('Yaw-moment contributions');
legend('Longitudinal forces','Lateral forces','Total','Location','best');
%% Friction-circle check

t = histDin.t(:);
Fx = histDin.Fxw;
Fy = histDin.Fyw;
Fz = histDin.Fzw;

% Adhesion utilization per wheel
Fmax = Fz .* p.muw;
eta = hypot(Fx, Fy) ./ Fmax;

% Lateral acceleration from forces
delta = atan((p.ld + p.lt)/geom.R);
delta_w = [delta, delta, 0, 0];

Fy_chasis = Fx.*sin(delta_w) + Fy.*cos(delta_w);
ay_real = sum(Fy_chasis, 2)/(p.m*p.g);

% Plots
figure('Color','w');

subplot(2,1,1)
plot(t, eta, 'LineWidth',1.3)
yline(1,'k--','Adhesion limit');
grid on;
ylabel('Utilization \eta');
legend('DI','DD','TI','TD','Location','best');
title('Friction-circle utilization');

subplot(2,1,2)
plot(t, ay_real, 'r','LineWidth',1.5)
hold on;
plot(t, histDin.vx(:).*histDin.r(:)/p.g, 'b--');
grid on;
xlabel('Time [s]');
ylabel('a_y [g]');
legend('Actual forces','Approximation vx*r');
title('Lateral-acceleration comparison');

% Numerical check
fprintf('Maximum utilization per wheel:\n');
disp(max(eta,[],1));

fprintf('Maximum lateral acceleration: %.3f g\n', ...
    max(abs(ay_real)));
fprintf('\n--- FOUR-WHEEL MODEL SUMMARY ---\n');
fprintf('Final speed: %.2f m/s\n', histDin.vx(end));
fprintf('Final yaw rate: %.3f rad/s\n', histDin.r(end));
fprintf('Max |slip angle| per wheel [deg]:');
fprintf('%.2f ', max(abs(rad2deg(histDin.alpha_w)),[],1));
fprintf('\nMax |Fx| per wheel [N]:');
fprintf('%.1f ', max(abs(histDin.Fxw),[],1));
fprintf('\nMax |Fy| per wheel [N]:');
fprintf('%.1f ', max(abs(histDin.Fyw),[],1));

