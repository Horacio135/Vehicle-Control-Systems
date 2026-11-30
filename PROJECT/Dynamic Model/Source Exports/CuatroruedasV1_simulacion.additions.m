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
p.drive_w = [0.25,0.25,0.25,0.25];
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

    % Individual lateral saturation of all four wheels
    Fymax_w = p.muw.*Fzw;
    Fyw = max(min(Fyw, Fymax_w), -Fymax_w); 

    % Longitudinal grip
    % Longitudinal allocation per wheel

    if Fx >= 0
        Fxw = Fx .* p.drive_w;

% --- Fragmento propio ---
        Fxw = Fx .* p.brake_w;

% --- Fragmento propio ---

    % Individual longitudinal saturation
    Fxmax_w = p.muw .* Fzw;
    Fxw = max(min(Fxw, Fxmax_w), -Fxmax_w);
    
    % Chassis-frame components of lateral forces
    Fxw_chasis = Fxw .* cos(delta_w) - Fyw .* sin(delta_w);

    Fyw_chasis = Fxw .* sin(delta_w) + Fyw .* cos(delta_w);

    % Resultant forces and moment
    SumFx = sum(Fxw_chasis); % Total longitudinal force
    SumFy = sum(Fyw_chasis); % Total lateral force
    SumMz = sum(p.xw .* Fyw_chasis - p.yw .* Fxw_chasis); % Yaw moment about the CG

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


% --- Fragmento propio ---


% --- Fragmento propio ---


% --- Fragmento propio ---


% --- Fragmento propio ---


% --- Fragmento propio ---


% --- Fragmento propio ---


% --- Fragmento propio ---


% --- Fragmento propio ---


% --- Fragmento propio ---






