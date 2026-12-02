function p = column_parameters()
% All fixed numbers used in the project, in one place.
% Column A data: Skogestad (1997). Energy and cost data: see README.

%% Column A
p.alpha = 1.5;        % relative volatility [-]
p.NT    = 41;         % stages: 1 = reboiler, 2-40 = trays, 41 = total condenser
p.NF    = 21;         % feed stage (counted from the bottom)
p.F0    = 1.0;        % feed flow [kmol/min], saturated liquid
p.zF0   = 0.5;        % feed composition [mole fraction of light component]
p.L0    = 2.70629;    % nominal reflux [kmol/min]
p.V0    = 3.20629;    % nominal boilup [kmol/min]
p.M0    = 0.5;        % liquid holdup per stage [kmol]
p.tauL  = 0.063;      % tray liquid-flow time constant [min]
% NOTE: column_dynamics.m keeps its own copy of these numbers, because the
% Simulink MATLAB Function block calls it directly. Change both together.

%% Product specifications and published reference values
p.xD_spec = 0.99;     % distillate must be at least 0.99
p.xB_spec = 0.01;     % bottoms must be at most 0.01
p.K_published = [0.8754 -0.8618; 1.0846 -1.0982];   % LV gains, Skogestad (1997)

%% Control
p.analyser_delay = 1.0;   % composition measurement delay [min]
p.tau_c          = 5;     % IMC closed-loop time constant [min]
p.limit_fraction = 0.5;   % PI output limits: +/-50 % of the nominal flow

%% Closed-loop tests (Simulink)
p.model_name   = 'column_control';
p.t_step       = 10;      % time of setpoint / disturbance steps [min]
p.t_end        = 600;     % simulation length [min]
p.offspec_band = 1e-4;    % "off-spec time" counts deviations beyond this
p.test_names = {'F +10%', 'F -10%', 'zF +10%', 'zF -10%'};
p.test_dF    = [0.10  -0.10  0      0    ];   % fractional change in F
p.test_dzF   = [0      0     0.10  -0.10 ];   % relative change in zF (0.55 / 0.45)

%% Energy and cost assumptions
p.dHvap      = 30700;     % latent heat of column mixture [kJ/kmol] (benzene, NIST)
p.hours      = 8000;      % operating hours per year
p.h_fg       = 2107.42;   % latent heat of 5-bar saturated steam [kJ/kg]
p.h_steam    = 2747.54;   % enthalpy of 5-bar saturated steam [kJ/kg]
p.h_feed     = 417.51;    % boiler feed water at about 100 C [kJ/kg]
p.GCV_coal   = 4500;      % gross calorific value of coal [kcal/kg]
p.coal_price = 7000;      % coal price [Rs per tonne]
p.eta_boiler = 0.75;      % boiler efficiency [-]
end
