function A = column_analysis(p)
% Steady-state and dynamic calculations on the nonlinear Column A model:
%   1. steady state and validation against the published values
%   2. +/-1 % step tests (shows the nonlinearity)
%   3. +/-0.01 % step tests and FOPDT models (Smith's two-point method)
%   4. steady-state gains by central differences, RGA and Niederlinski index

NT   = p.NT;
opts = odeset('RelTol', 1e-10, 'AbsTol', 1e-12);

%% 1. Steady state
% Integrate the dynamic model from a flat profile until nothing changes.
% At nominal flows the holdups stay at M0, so only the compositions move.
s_start = [0.5*ones(NT,1); p.M0*ones(NT,1)];
[~, s]  = ode15s(@(t,s) column_dynamics(t, s, p.L0, p.V0, p.F0, p.zF0), [0 5000], s_start, opts);
state0  = s(end,:)';
x  = state0(1:NT);
y  = p.alpha*x ./ (1 + (p.alpha-1)*x);
xD0 = x(NT);   xB0 = x(1);

D = p.V0 - p.L0;              % perfect level control
B = p.L0 + p.F0 - p.V0;
max_dxdt   = max(abs(column_dynamics(0, state0, p.L0, p.V0, p.F0, p.zF0)));
comp_error = p.F0*p.zF0 - (D*xD0 + B*xB0);    % light component in - out

fprintf('\n===== 1. Steady state =====\n');
fprintf('xD = %.6f (published 0.99)   xB = %.6f (published 0.01)\n', xD0, xB0);
fprintf('D = %.5f, B = %.5f kmol/min, reflux ratio L/D = %.3f\n', D, B, p.L0/D);
fprintf('Largest |ds/dt| = %.1e,  component balance error = %.1e kmol/min\n', max_dxdt, comp_error);
fprintf('Feed-tray liquid x21 = %.4f\n', x(p.NF));

%% 2. +/-1 % step tests
t = (0:0.5:4000)';                       % [min]
steps = [ 1  0;  -1  0;  0  1;  0 -1];   % rows: +L, -L, +V, -V (signs)
xD_1pc = zeros(numel(t), 4);   xB_1pc = zeros(numel(t), 4);
fprintf('\n===== 2. +/-1 %% steps: gain = final change / input change =====\n');
fprintf('Step       xD/u      xB/u\n');
labels = {'+1% L', '-1% L', '+1% V', '-1% V'};
for k = 1:4
    dL = steps(k,1)*0.01*p.L0;   dV = steps(k,2)*0.01*p.V0;
    [xD_1pc(:,k), xB_1pc(:,k)] = run_step(dL, dV, t, state0, p);
    du = dL + dV;                        % only one of them is non-zero
    fprintf('%-7s %8.4f  %8.4f\n', labels{k}, xD_1pc(end,k)/du, xB_1pc(end,k)/du);
end

%% 3. +/-0.01 % step tests and FOPDT models
% Up and down responses are averaged and divided by the step size, so each
% curve g is the response per unit input; its final value is the gain.
dL = 1e-4*p.L0;   dV = 1e-4*p.V0;
[xD_Lu, xB_Lu] = run_step(+dL, 0, t, state0, p);
[xD_Ld, xB_Ld] = run_step(-dL, 0, t, state0, p);
[xD_Vu, xB_Vu] = run_step(0, +dV, t, state0, p);
[xD_Vd, xB_Vd] = run_step(0, -dV, t, state0, p);
g = [(xD_Lu - xD_Ld)/(2*dL), (xD_Vu - xD_Vd)/(2*dV), ...    % columns: G11 G12
     (xB_Lu - xB_Ld)/(2*dL), (xB_Vu - xB_Vd)/(2*dV)];       %          G21 G22

Kv = zeros(1,4);  tauv = zeros(1,4);  theta_fit = zeros(1,4);
for k = 1:4
    [Kv(k), tauv(k), theta_fit(k)] = fit_fopdt(t, g(:,k));
end
thetav = max(theta_fit, 0);              % a dead time cannot be negative

% FOPDT step responses (per unit input) and fit errors
f = zeros(size(g));
for k = 1:4
    f(:,k) = Kv(k) * (1 - exp(-(t - thetav(k))/tauv(k))) .* (t >= thetav(k));
end
fit_error = 100 * max(abs(f - g)) ./ abs(Kv);

fprintf('\n===== 3. FOPDT models from +/-0.01 %% steps =====\n');
% Up gain minus down gain, relative to the average gain (same order as Kv)
asym = [(xD_Lu(end) + xD_Ld(end))/dL, (xD_Vu(end) + xD_Vd(end))/dV, ...
        (xB_Lu(end) + xB_Ld(end))/dL, (xB_Vu(end) + xB_Vd(end))/dV] ./ Kv;
fprintf('Largest difference between up and down gains: %.1f %%\n', 100*max(abs(asym)));
names = {'G11 xD/L', 'G12 xD/V', 'G21 xB/L', 'G22 xB/V'};
fprintf('Element        K       tau   theta(fit)  theta(used)  fit error\n');
for k = 1:4
    fprintf('%-9s %8.4f %8.1f %9.2f %10.2f %9.2f %%\n', names{k}, Kv(k), tauv(k), ...
            theta_fit(k), thetav(k), fit_error(k));
end

% Combined test: L and V raised together (D unchanged). The FOPDT matrix
% misses the fast internal-flow mode, so this is its weak point.
dLV = 0.0003;
[xD_cu, xB_cu] = run_step(+dLV, +dLV, t, state0, p);
[xD_cd, xB_cd] = run_step(-dLV, -dLV, t, state0, p);
xD_both = (xD_cu - xD_cd)/2;   xB_both = (xB_cu - xB_cd)/2;
err_D = 100*max(abs((f(:,1) + f(:,2))*dLV - xD_both)) / abs(xD_both(end));
err_B = 100*max(abs((f(:,3) + f(:,4))*dLV - xB_both)) / abs(xB_both(end));
fprintf('Combined L+V step, FOPDT matrix error: xD %.0f %%, xB %.0f %%\n', err_D, err_B);

%% 4. Steady-state gains by central differences, RGA, Niederlinski index
% The RGA is very sensitive to the gains, so they are also taken directly
% from steady states of the nonlinear model, with shrinking step sizes.
fprintf('\n===== 4. Steady-state gains and RGA =====\n');
fprintf('  Step      K11      K12      K21      K22   lambda11\n');
gain_table = zeros(4, 6);
h_list = [1e-2 1e-3 1e-4 1e-5];
for j = 1:4
    h = h_list(j);
    [xD_Lp, xB_Lp] = steady_state(p.L0*(1+h), p.V0, state0, p);
    [xD_Lm, xB_Lm] = steady_state(p.L0*(1-h), p.V0, state0, p);
    [xD_Vp, xB_Vp] = steady_state(p.L0, p.V0*(1+h), state0, p);
    [xD_Vm, xB_Vm] = steady_state(p.L0, p.V0*(1-h), state0, p);
    K_ss = [(xD_Lp - xD_Lm)/(2*h*p.L0), (xD_Vp - xD_Vm)/(2*h*p.V0);
            (xB_Lp - xB_Lm)/(2*h*p.L0), (xB_Vp - xB_Vm)/(2*h*p.V0)];
    lambda11 = K_ss(1,1)*K_ss(2,2) / det(K_ss);
    gain_table(j,:) = [100*h, K_ss(1,1), K_ss(1,2), K_ss(2,1), K_ss(2,2), lambda11];
    fprintf('%6.3f%%  %7.4f  %7.4f  %7.4f  %7.4f  %8.2f\n', gain_table(j,:));
end
fprintf('Published:  0.8754  -0.8618   1.0846  -1.0982     35.94\n');

% K_ss now holds the smallest-step (converged) gains
RGA = [lambda11, 1-lambda11; 1-lambda11, lambda11];
NI  = det(K_ss) / (K_ss(1,1)*K_ss(2,2));
V_follows_L = -K_ss(2,1)/K_ss(2,2);                       % with xB held constant
K11_closed  = K_ss(1,1) - K_ss(1,2)*K_ss(2,1)/K_ss(2,2);  % xD/L gain, xB loop closed
fprintf('RGA = [%.2f %.2f; %.2f %.2f],  Niederlinski index = %.4f\n', RGA', NI);
fprintf('With xB held: V follows L by %.4f, so xD/L gain falls %.4f -> %.4f\n', ...
        V_follows_L, K_ss(1,1), K11_closed);

%% Results
A.state0 = state0;   A.x = x;   A.y = y;   A.xD0 = xD0;   A.xB0 = xB0;
A.t = t;   A.xD_1pc = xD_1pc;   A.xB_1pc = xB_1pc;   A.g = g;   A.f = f;
A.K     = [Kv(1) Kv(2); Kv(3) Kv(4)];            % FOPDT gains (used for tuning)
A.tau   = [tauv(1) tauv(2); tauv(3) tauv(4)];
A.theta = [thetav(1) thetav(2); thetav(3) thetav(4)];
A.theta_fit = theta_fit;   A.fit_error = fit_error;
A.K_ss = K_ss;   A.gain_table = gain_table;   A.RGA = RGA;   A.lambda11 = lambda11;   A.NI = NI;
% Nominal operating point for the Simulink model
A.op = struct('state0', state0, 'L0', p.L0, 'V0', p.V0, 'xD0', xD0, 'xB0', xB0);
end


%% Local functions
function [dxD, dxB] = run_step(dL, dV, t, state0, p)
% Steps L by dL and V by dV at t = 0; returns deviations of xD and xB.
opts = odeset('RelTol', 1e-10, 'AbsTol', 1e-12);
[~, s] = ode15s(@(t,s) column_dynamics(t, s, p.L0+dL, p.V0+dV, p.F0, p.zF0), t, state0, opts);
dxD = s(:,p.NT) - state0(p.NT);
dxB = s(:,1)    - state0(1);
end

function [K, tau, theta] = fit_fopdt(t, g)
% Smith's two-point method: times at 28.3 % and 63.2 % of the final change.
K = g(end);
frac = g / K;
t28 = interp_time(t, frac, 0.283);
t63 = interp_time(t, frac, 0.632);
tau   = 1.5*(t63 - t28);
theta = t63 - tau;
end

function tx = interp_time(t, frac, level)
% Time at which frac first reaches level (linear interpolation).
i  = find(frac >= level, 1);
tx = t(i-1) + (level - frac(i-1)) * (t(i) - t(i-1)) / (frac(i) - frac(i-1));
end

function [xD, xB] = steady_state(L, V, state0, p)
% Runs the column for 6000 min (about 30 time constants) at fixed L and V.
opts = odeset('RelTol', 1e-11, 'AbsTol', 1e-13);
[~, s] = ode15s(@(t,s) column_dynamics(t, s, L, V, p.F0, p.zF0), [0 6000], state0, opts);
xD = s(end, p.NT);
xB = s(end, 1);
end
