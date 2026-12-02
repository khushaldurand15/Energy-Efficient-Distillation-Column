function dsdt = column_dynamics(~, s, L, V, F, zF)
% Dynamic model of Skogestad's Column A (LV configuration).
%
% States s (82 values):
%   s(1:41)  = x, liquid mole fraction of light component on stages 1..41
%   s(42:82) = M, liquid holdup on stages 1..41 [kmol]
% Inputs:
%   L  = reflux [kmol/min]      V  = boilup [kmol/min]
%   F  = feed [kmol/min]        zF = feed composition [mole fraction]
%
% Assumptions: same as Stage 1 (constant alpha, constant molar overflow,
% equilibrium stages, total condenser, saturated-liquid feed), plus:
%   - linearised tray hydraulics: more holdup on a tray -> more liquid
%     flows over its weir, with time constant tauL
%   - perfect level control: condenser and reboiler holdups stay constant,
%     so dM/dt = 0 for stages 1 and 41

    % Column A data
    alpha = 1.5;  NT = 41;  NF = 21;
    tauL  = 0.063;          % liquid flow time constant on each tray [min]
    M0    = 0.5;            % nominal holdup on each stage [kmol]
    L_nominal = 2.70629;    % nominal reflux [kmol/min]
    F_nominal = 1.0;        % nominal feed [kmol/min]

    x = s(1:NT);
    M = s(NT+1:2*NT);

    % VLE: vapour composition from constant relative volatility
    y = alpha*x ./ (1 + (alpha-1)*x);

    % Liquid flow leaving each stage [kmol/min]
    % Trays: nominal flow + extra flow when holdup is above nominal (weir).
    % The nominal flows are FIXED numbers, so a change in L or F reaches
    % the lower trays only as holdup builds up tray by tray.
    L_out = zeros(NT,1);
    L_out(2:NF)      = (L_nominal + F_nominal) + (M(2:NF) - M0)/tauL;  % stages 2..21
    L_out(NF+1:NT-1) = L_nominal + (M(NF+1:NT-1) - M0)/tauL;         % stages 22..40
    L_out(NT)        = L;   % reflux from the condenser (manipulated input)

    % Product flows (perfect level control)
    D = V - L;              % condenser: vapour in = reflux + distillate
    B = L_out(2) - V;       % reboiler: liquid in = vapour out + bottoms

    dMdt  = zeros(NT,1);    % stays 0 for stages 1 and 41
    dMxdt = zeros(NT,1);    % rate of change of (holdup x composition)

    % Trays 2..40: total balance and light-component balance
    for i = 2:NT-1
        dMdt(i)  = L_out(i+1) - L_out(i);       % vapour in = vapour out (CMO)
        dMxdt(i) = L_out(i+1)*x(i+1) + V*y(i-1) - L_out(i)*x(i) - V*y(i);
    end

    % Feed stage: the feed enters as saturated liquid
    dMdt(NF)  = dMdt(NF)  + F;
    dMxdt(NF) = dMxdt(NF) + F*zF;

    % Reboiler (stage 1) and condenser (stage 41): constant holdup
    dMxdt(1)  = L_out(2)*x(2) - V*y(1) - B*x(1);
    dMxdt(NT) = V*y(NT-1) - (L + D)*x(NT);

    % Composition change from the product rule: d(Mx)/dt = M dx/dt + x dM/dt
    dxdt = (dMxdt - x.*dMdt) ./ M;

    dsdt = [dxdt; dMdt];
end
