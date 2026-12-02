% Energy-Efficient Distillation Column Using Improved Process Control
% Runs the whole project in order. Each step prints its results; the last
% section compares the key numbers with the values reported.
%
% Run time: about 3 min without the energy step, 15-20 min with it.

clear; clc; close all;
run_energy = true;      % set to false to skip the slow setpoint back-off search

%% 1. Parameters
p = column_parameters();

%% 2. Steady state, step tests, FOPDT models, RGA (MATLAB, nonlinear model)
A = column_analysis(p);

%% 3. Controller design: IMC-based PI + feedforward
ctrl = controller_design(p, A);

%% 4. Simulink model (built once; delete column_control.slx to rebuild)
if ~isfile([p.model_name '.slx'])
    build_simulink_model(p, ctrl, A.op);
end
load_system(p.model_name);

%% 5. Closed-loop tests: setpoint, disturbances, robustness
CL = closed_loop_tests(p, A, ctrl);

%% 6. Energy and cost
if run_energy
    E = energy_analysis(p, A, ctrl, CL);
else
    E = [];
end

%% 7. Figures (saved in ./figures) and results file
make_plots(p, A, CL, E);
save('results.mat', 'p', 'A', 'ctrl', 'CL', 'E');

%% 8. Summary: this run vs the values in the report
fprintf('\n===== Summary: this run vs report =====\n');
summary = {
    'xD at steady state',               A.xD0,                          0.990000
    'lambda11 (RGA)',                    A.lambda11,                     35.94
    'Kc1 (xD-L)',                        ctrl.Kc1,                       35.60
    'tauI1 [min]',                       ctrl.tauI1,                     24.91
    'Kc2 (xB-V)',                        ctrl.Kc2,                      -29.44
    'tauI2 [min]',                       ctrl.tauI2,                     24.00
    'IAE xD, F +10 %, base PI',          CL.T.IAE_xD(1),                 0.1892
    'IAE xD, F +10 %, PI + FF',          CL.T.IAE_xD(2),                 0.0148
    'Worst off-spec xD, base PI',        CL.worst_xD(1),                 0.00192
    'Worst off-spec xD, PI + FF',        CL.worst_xD(2),                 0.00123};
if run_energy
    summary = [summary; {
    'Reboiler duty saving [%]',          E.saving_pct,                   1.95
    'Annual saving [Rs lakh]',           E.money_lakh,                   5.34}];
end
fprintf('%-30s %12s %12s\n', 'Quantity', 'This run', 'Report');
for i = 1:size(summary, 1)
    fprintf('%-30s %12.5g %12.5g\n', summary{i,:});
end

% Leave the workspace ready to open and run column_control.slx by hand
% (improved case; set ff_on = 0 in the workspace for the base case)
simulate_column(p, ctrl, A.op, struct('ff_on', 1), false);
