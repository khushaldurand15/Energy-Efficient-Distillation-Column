function E = energy_analysis(p, A, ctrl, CL)
% Energy and cost:
%   1. boilup needed for each distillate purity (steady state)
%   2. same setpoints: does better control alone save energy?
%   3. tightest setpoints that stay on spec in all four disturbances
%   4. reboiler duty, % saving, annual energy, steam and cost
% Runs about 30 Simulink simulations: allow 10-15 minutes.

%% 1. Purity vs boilup (xB held at 0.01)
xD_list = 0.990:0.001:0.995;
V_list  = zeros(size(xD_list));
s = A.state0;   L = p.L0;   V = p.V0;
for j = 1:numel(xD_list)
    [L, V, s] = solve_targets(xD_list(j), 0.01, A.K_ss, s, L, V, p);
    V_list(j) = V;
end
fprintf('\n===== 8. Energy =====\n');
fprintf('Boilup for xD = 0.990 ... 0.995 (xB = 0.01): +%.2f %% over the range\n', ...
        100*(V_list(end)/V_list(1) - 1));

%% 2. Same setpoints: total boilup over 600 min after a feed step
dV_same = zeros(1, 2);
dF_same = [0.10 -0.10];
for j = 1:2
    V_total = zeros(1, 2);
    for k = 1:2
        r = simulate_column(p, ctrl, A.op, struct('ff_on', k-1, 'dF', dF_same(j)));
        V_total(k) = trapz(r.t, r.V);
    end
    dV_same(j) = 100*(V_total(2) - V_total(1))/V_total(1);
end
fprintf('Same setpoints, boilup used by PI + FF vs base: %+.2f %% (F +10 %%), %+.2f %% (F -10 %%)\n', dV_same);

%% 3. Tightest safe setpoints, found the same way for both systems
% Start at spec + worst off-spec deviation (from the disturbance tests),
% re-run all four disturbances from the steady state at that setpoint,
% move closer by the margin left over, and repeat until it is almost zero.
tol = 3e-5;
result = zeros(2, 6);          % per system: xD_sp, xB_sp, L, V, margin_xD, margin_xB
for k = 1:2
    backoff_xD = CL.worst_xD(k);   backoff_xB = CL.worst_xB(k);
    s = A.state0;   L = p.L0;   V = p.V0;
    fprintf('%s:\n', CL.sys_names{k});
    for iter = 1:6
        xD_sp = p.xD_spec + backoff_xD;
        xB_sp = p.xB_spec - backoff_xB;
        [L, V, s] = solve_targets(xD_sp, xB_sp, A.K_ss, s, L, V, p);
        op = struct('state0', s, 'L0', L, 'V0', V, 'xD0', xD_sp, 'xB0', xB_sp);

        min_xD = 1;   max_xB = 0;      % worst case over the four disturbances
        for i = 1:4
            r = simulate_column(p, ctrl, op, struct('ff_on', k-1, 'dF', p.test_dF(i), 'dzF', p.test_dzF(i)));
            min_xD = min(min_xD, min(r.xD));
            max_xB = max(max_xB, max(r.xB));
        end
        margin_xD = min_xD - p.xD_spec;        % positive = still on spec
        margin_xB = p.xB_spec - max_xB;
        fprintf('  iter %d: xD sp %.5f, xB sp %.5f, V = %.5f, margins %+.6f / %+.6f\n', ...
                iter, xD_sp, xB_sp, V, margin_xD, margin_xB);

        if margin_xD >= 0 && margin_xB >= 0    % on spec: keep this setpoint
            result(k,:) = [xD_sp, xB_sp, L, V, margin_xD, margin_xB];
            if margin_xD < tol && margin_xB < tol
                break
            end
        end
        backoff_xD = backoff_xD - margin_xD;    % move closer (or back if negative)
        backoff_xB = backoff_xB - margin_xB;
    end
end

%% 4. Reboiler duty and annual savings
% Constant molar overflow: each kmol of boilup is vaporised in the reboiler,
% so Q_R = V * dHvap.  Steam cost = coal per tonne of steam x coal price.
Q   = result(:,4)' * p.dHvap / 60;                 % [kW], kJ/min -> kJ/s
dQ  = Q(1) - Q(2);
saving_pct = 100*dQ/Q(1);
steam_cost = (p.h_steam - p.h_feed) / (p.GCV_coal*4.1868*p.eta_boiler) * p.coal_price;  % Rs/t
energy_GJ  = dQ*p.hours*3600/1e6;
steam_t    = dQ*p.hours*3600/p.h_fg/1000;
money_lakh = steam_t*steam_cost/1e5;

fprintf('Setpoints xD / xB: base %.5f / %.5f,  FF %.5f / %.5f\n', result(1,1:2), result(2,1:2));
fprintf('Reboiler duty: %.1f kW -> %.1f kW,  saving %.1f kW = %.2f %%\n', Q, dQ, saving_pct);
fprintf('Per year: %.0f GJ, %.0f t of steam, Rs %.2f lakh (steam Rs %.0f/t, fuel only)\n', ...
        energy_GJ, steam_t, money_lakh, steam_cost);

%% Results
E.xD_list = xD_list;   E.V_list = V_list;   E.dV_same = dV_same;
E.result = result;     E.Q = Q;   E.saving_pct = saving_pct;
E.energy_GJ = energy_GJ;   E.steam_t = steam_t;   E.money_lakh = money_lakh;
end


%% Local function
function [L, V, state] = solve_targets(xD_target, xB_target, K, state, L, V, p)
% Finds the L and V that give the target compositions at steady state.
% Newton's method with the steady-state gain matrix K as a fixed Jacobian:
% run to steady state, compare with targets, correct [L; V] by K \ error.
opts = odeset('RelTol', 1e-10, 'AbsTol', 1e-12);
for iter = 1:30
    [~, s] = ode15s(@(t,s) column_dynamics(t, s, L, V, p.F0, p.zF0), [0 6000], state, opts);
    state = s(end,:)';
    err = [xD_target - state(p.NT);  xB_target - state(1)];
    if max(abs(err)) < 1e-7
        return
    end
    step = K \ err;
    L = L + step(1);
    V = V + step(2);
end
warning('solve_targets: not converged (error %.1e)', max(abs(err)));
end
