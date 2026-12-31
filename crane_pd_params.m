%CRANE_PD_PARAMS  Parameters for the cart PD case (crane_pd.slx).
%
% Same crane as the open-loop case: everything comes from crane_params, then
% only what differs is overwritten here.

crane_params;

%% Plant: cart friction 10 times lower than the open-loop case
b = 1;           % cart viscous friction [N*s/m]

%% Move and specification
x_ref = 3;       % cart move [m]
band = 0.10;     % max load overshoot, and settling band around x_ref [m]
t_stop = 40;     % simulation stop time [s]

%% PD on cart position, D on measured cart velocity: F = Kp*(x_ref - x) - Kd*v
Kp = 4.7;        % [N/m]
Kd = 12;         % [N*s/m]

model_name = 'crane_pd';
