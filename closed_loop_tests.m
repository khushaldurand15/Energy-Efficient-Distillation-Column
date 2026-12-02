function CL = closed_loop_tests(p, A, ctrl)
% Closed-loop tests in Simulink:
%   1. setpoint step in xD (base case)
%   2. four disturbances x two control systems, with performance metrics
%   3. robustness: feed +10 % with reflux 20 % low and boilup 20 % high

op = A.op;
sys_names = {'Base PI', 'PI + feedforward'};

%% 1. Setpoint test: xD setpoint 0.990 -> 0.991 at t = 10 min
sp = simulate_column(p, ctrl, op, struct('ff_on', 0, 'dxD_sp', 0.001));
[tq, iq] = unique(sp.t, 'last');                      % remove repeated time points
frac_5min = (interp1(tq, sp.xD(iq), p.t_step + 5) - op.xD0) / 0.001;
fprintf('\n===== 6. Setpoint test (base case, xD setpoint +0.001) =====\n');
fprintf('Change reached after 5 min: %.0f %%,  largest xB deviation: %.5f\n', ...
        100*frac_5min, max(abs(sp.xB - op.xB0)));
fprintf('Final errors: xD %.1e, xB %.1e;  final L = %.4f, V = %.4f kmol/min\n', ...
        sp.xD(end) - (op.xD0 + 0.001), sp.xB(end) - op.xB0, sp.L(end), sp.V(end));

%% 2. Disturbance tests
res = cell(4, 2);
for i = 1:4
    for k = 1:2
        tst = struct('ff_on', k-1, 'dF', p.test_dF(i), 'dzF', p.test_dzF(i));
        res{i,k} = simulate_column(p, ctrl, op, tst);
    end
end

% Metrics (setpoints are 0.99 and 0.01 throughout)
%   IAE           integral of |x - setpoint| over 0-600 min
%   off-spec peak largest deviation on the off-spec side (xD < 0.99, xB > 0.01)
%   off-spec time time spent more than 0.0001 on the off-spec side
%   std xD        standard deviation of xD after the step (even 0.1-min grid)
M = zeros(8, 9);    % columns: IAE xD, IAE xB, peak xD, peak xB, offpk xD, offpk xB, offt xD, offt xB, std xD
row = 0;
for i = 1:4
    for k = 1:2
        row = row + 1;
        r  = res{i,k};
        eD = r.xD - op.xD0;   eB = r.xB - op.xB0;
        [tq, iq] = unique(r.t, 'last');
        tu = (p.t_step:0.1:p.t_end)';
        M(row,:) = [trapz(r.t, abs(eD)), trapz(r.t, abs(eB)), max(abs(eD)), max(abs(eB)), ...
                    max(0, -min(eD)), max(0, max(eB)), ...
                    trapz(r.t, double(eD < -p.offspec_band)), trapz(r.t, double(eB > p.offspec_band)), ...
                    std(interp1(tq, r.xD(iq), tu))];
    end
end

Test   = repelem(string(p.test_names(:)), 2);
System = repmat(string(sys_names(:)), 4, 1);
T = array2table(M, 'VariableNames', {'IAE_xD', 'IAE_xB', 'Peak_xD', 'Peak_xB', ...
    'OffSpecPeak_xD', 'OffSpecPeak_xB', 'OffSpecTime_xD', 'OffSpecTime_xB', 'Std_xD'});
T = [table(Test, System), T];

fprintf('\n===== 7. Disturbance rejection =====\n');
fprintf('%-8s %-17s %7s %7s %9s %9s %8s %8s\n', 'Test', 'System', 'IAE xD', 'IAE xB', ...
        'offpk xD', 'offpk xB', 'offt xD', 'offt xB');
for r = 1:8
    fprintf('%-8s %-17s %7.4f %7.4f %9.5f %9.5f %8.1f %8.1f\n', Test(r), System(r), M(r,[1 2 5 6 7 8]));
end

% Worst off-spec deviation over the four disturbances (sets the safety margin)
worst_xD = [max(M(1:2:end, 5)), max(M(2:2:end, 5))];    % [base, feedforward]
worst_xB = [max(M(1:2:end, 6)), max(M(2:2:end, 6))];
fprintf('Worst off-spec deviation: xD %.5f -> %.5f,  xB %.5f -> %.5f (base -> FF)\n', ...
        worst_xD, worst_xB);

%% 3. Robustness: feed +10 %, reflux delivers 20 % less change, boilup 20 % more
IAE_robust = zeros(2, 2);    % rows: base, FF; columns: xD, xB
for k = 1:2
    r = simulate_column(p, ctrl, op, struct('ff_on', k-1, 'dF', 0.10, 'eL', -0.2, 'eV', 0.2));
    IAE_robust(k,:) = [trapz(r.t, abs(r.xD - op.xD0)), trapz(r.t, abs(r.xB - op.xB0))];
end
fprintf('Robustness (F +10 %%, L -20 %%, V +20 %%): IAE xD %.4f -> %.4f, xB %.4f -> %.4f\n', ...
        IAE_robust(:,1), IAE_robust(:,2));

%% Results
CL.sp = sp;   CL.res = res;   CL.T = T;   CL.sys_names = sys_names;
CL.worst_xD = worst_xD;   CL.worst_xB = worst_xB;   CL.IAE_robust = IAE_robust;
end
