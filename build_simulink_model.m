function build_simulink_model(p, ctrl, op)
% Builds column_control.slx: the nonlinear column with two PI loops,
% analyser delays, disturbances, and feedforward from the feed flow.
%   ff_on = 0 -> base case (PI only),  ff_on = 1 -> improved case (PI + FF)
%   eL, eV    -> actuator errors, used only in the robustness test
% All block values are workspace variables (set by simulate_column.m).

simulate_column(p, ctrl, op, struct(), false);    % put the variables in the workspace

mdl = p.model_name;
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl);
open_system(mdl);
% ode15s: the column is stiff (tray hydraulics ~0.06 min, compositions ~200 min)
set_param(mdl, 'Solver', 'ode15s', 'StopTime', 't_end', ...
          'RelTol', '1e-8', 'AbsTol', '1e-10', 'MaxStep', '1', ...
          'ReturnWorkspaceOutputs', 'on');

%% Setpoints and errors
add_block('simulink/Sources/Step', [mdl '/Setpoint xD'], ...
    'Time', 't_sp', 'Before', 'xD0', 'After', 'xD0 + dxD_sp', 'Position', [30 40 80 80]);
add_block('simulink/Sources/Step', [mdl '/Setpoint xB'], ...
    'Time', 't_sp', 'Before', 'xB0', 'After', 'xB0 + dxB_sp', 'Position', [30 340 80 380]);
add_block('simulink/Math Operations/Sum', [mdl '/Error xD'], 'Inputs', '+-', 'Position', [130 45 160 75]);
add_block('simulink/Math Operations/Sum', [mdl '/Error xB'], 'Inputs', '+-', 'Position', [130 345 160 375]);

%% PI controllers (parallel form P + I/s; output = change in L or V)
% ZeroCross off: with the error at round-off level, the anti-windup sign
% check flips constantly and the solver stalls.
add_block('simulink/Continuous/PID Controller', [mdl '/PI xD-L'], ...
    'Controller', 'PI', 'Form', 'Parallel', 'P', 'Kc1', 'I', 'Kc1/tauI1', ...
    'LimitOutput', 'on', 'UpperSaturationLimit', 'dL_max', 'LowerSaturationLimit', '-dL_max', ...
    'AntiWindupMode', 'clamping', 'ZeroCross', 'off', 'Position', [200 40 270 80]);
add_block('simulink/Continuous/PID Controller', [mdl '/PI xB-V'], ...
    'Controller', 'PI', 'Form', 'Parallel', 'P', 'Kc2', 'I', 'Kc2/tauI2', ...
    'LimitOutput', 'on', 'UpperSaturationLimit', 'dV_max', 'LowerSaturationLimit', '-dV_max', ...
    'AntiWindupMode', 'clamping', 'ZeroCross', 'off', 'Position', [200 340 270 380]);

%% Feedforward from the measured feed flow
add_block('simulink/Sources/Step', [mdl '/Feed flow F'], ...
    'Time', 't_dist', 'Before', 'F0', 'After', 'F0*(1 + dF)', 'Position', [30 480 80 520]);
add_block('simulink/Sources/Constant', [mdl '/F0'], 'Value', 'F0', 'Position', [40 550 70 570]);
add_block('simulink/Math Operations/Sum', [mdl '/Feed change'], 'Inputs', '+-', 'Position', [130 495 160 525]);
add_block('simulink/Math Operations/Gain', [mdl '/FF to L'], ...
    'Gain', 'ff_on*L0/F0', 'Position', [300 170 350 200]);
add_block('simulink/Continuous/Transfer Fcn', [mdl '/FF lag'], ...
    'Numerator', '1', 'Denominator', '[tau_ff 1]', 'Position', [200 440 260 470]);
add_block('simulink/Math Operations/Gain', [mdl '/FF to V'], ...
    'Gain', 'ff_on*V0/F0', 'Position', [300 440 350 470]);

%% Total change in each flow (PI + feedforward), actuator error, nominal flow
add_block('simulink/Math Operations/Sum', [mdl '/dL total'], 'Inputs', '++', 'Position', [400 70 430 110]);
add_block('simulink/Math Operations/Sum', [mdl '/dV total'], 'Inputs', '++', 'Position', [400 370 430 410]);
add_block('simulink/Math Operations/Gain', [mdl '/Actuator L'], 'Gain', '1 + eL', 'Position', [460 75 500 105]);
add_block('simulink/Math Operations/Gain', [mdl '/Actuator V'], 'Gain', '1 + eV', 'Position', [460 375 500 405]);
add_block('simulink/Sources/Constant', [mdl '/L0'], 'Value', 'L0', 'Position', [470 130 500 150]);
add_block('simulink/Sources/Constant', [mdl '/V0'], 'Value', 'V0', 'Position', [470 430 500 450]);
add_block('simulink/Math Operations/Sum', [mdl '/Reflux L'], 'Inputs', '++', 'Position', [540 85 570 115]);
add_block('simulink/Math Operations/Sum', [mdl '/Boilup V'], 'Inputs', '++', 'Position', [540 385 570 415]);

%% Column: MATLAB Function (balances) + Integrator (82 states)
add_block('simulink/Sources/Step', [mdl '/Feed composition zF'], ...
    'Time', 't_dist', 'Before', 'zF0', 'After', 'zF0*(1 + dzF)', 'Position', [540 600 590 640]);
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Column model'], ...
    'Position', [660 180 780 430]);
code = sprintf([ ...
    'function [dsdt, xD, xB] = column_model(s, L, V, F, zF)\n' ...
    '%% Nonlinear Column A: returns d(states)/dt and the product compositions\n' ...
    'dsdt = column_dynamics(0, s, L, V, F, zF);\n' ...
    'xD = s(41);   %% condenser liquid\n' ...
    'xB = s(1);    %% reboiler liquid\n']);
chart = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [mdl '/Column model']);
chart.Script = code;
add_block('simulink/Continuous/Integrator', [mdl '/Integrator'], ...
    'InitialCondition', 'state0', 'Position', [840 180 880 220]);
add_block('simulink/Continuous/Transport Delay', [mdl '/Analyser delay xD'], ...
    'DelayTime', 'analyser_delay', 'InitialOutput', 'xD0', 'Position', [860 270 910 300]);
add_block('simulink/Continuous/Transport Delay', [mdl '/Analyser delay xB'], ...
    'DelayTime', 'analyser_delay', 'InitialOutput', 'xB0', 'Position', [860 360 910 390]);

%% Scopes and logging
add_block('simulink/Sinks/Scope', [mdl '/Scope xD'], 'NumInputPorts', '2', 'Position', [980 180 1010 220]);
add_block('simulink/Sinks/Scope', [mdl '/Scope xB'], 'NumInputPorts', '2', 'Position', [980 460 1010 500]);
add_block('simulink/Sinks/To Workspace', [mdl '/Log xD'], 'VariableName', 'xD_sim', ...
    'SaveFormat', 'Timeseries', 'Position', [980 250 1040 280]);
add_block('simulink/Sinks/To Workspace', [mdl '/Log xB'], 'VariableName', 'xB_sim', ...
    'SaveFormat', 'Timeseries', 'Position', [980 400 1040 430]);
add_block('simulink/Sinks/To Workspace', [mdl '/Log L'], 'VariableName', 'L_sim', ...
    'SaveFormat', 'Timeseries', 'Position', [600 20 660 50]);
add_block('simulink/Sinks/To Workspace', [mdl '/Log V'], 'VariableName', 'V_sim', ...
    'SaveFormat', 'Timeseries', 'Position', [600 470 660 500]);

%% Connections
ar = {'autorouting', 'on'};
% Feedback loops
add_line(mdl, 'Setpoint xD/1', 'Error xD/1', ar{:});
add_line(mdl, 'Analyser delay xD/1', 'Error xD/2', ar{:});
add_line(mdl, 'Error xD/1', 'PI xD-L/1', ar{:});
add_line(mdl, 'Setpoint xB/1', 'Error xB/1', ar{:});
add_line(mdl, 'Analyser delay xB/1', 'Error xB/2', ar{:});
add_line(mdl, 'Error xB/1', 'PI xB-V/1', ar{:});
add_line(mdl, 'PI xD-L/1', 'dL total/1', ar{:});
add_line(mdl, 'PI xB-V/1', 'dV total/1', ar{:});
% Feedforward
add_line(mdl, 'Feed flow F/1', 'Feed change/1', ar{:});
add_line(mdl, 'F0/1', 'Feed change/2', ar{:});
add_line(mdl, 'Feed change/1', 'FF to L/1', ar{:});
add_line(mdl, 'FF to L/1', 'dL total/2', ar{:});
add_line(mdl, 'Feed change/1', 'FF lag/1', ar{:});
add_line(mdl, 'FF lag/1', 'FF to V/1', ar{:});
add_line(mdl, 'FF to V/1', 'dV total/2', ar{:});
% Actuators and nominal flows
add_line(mdl, 'dL total/1', 'Actuator L/1', ar{:});
add_line(mdl, 'Actuator L/1', 'Reflux L/1', ar{:});
add_line(mdl, 'L0/1', 'Reflux L/2', ar{:});
add_line(mdl, 'dV total/1', 'Actuator V/1', ar{:});
add_line(mdl, 'Actuator V/1', 'Boilup V/1', ar{:});
add_line(mdl, 'V0/1', 'Boilup V/2', ar{:});
% Column
add_line(mdl, 'Reflux L/1', 'Column model/2', ar{:});
add_line(mdl, 'Boilup V/1', 'Column model/3', ar{:});
add_line(mdl, 'Feed flow F/1', 'Column model/4', ar{:});
add_line(mdl, 'Feed composition zF/1', 'Column model/5', ar{:});
add_line(mdl, 'Column model/1', 'Integrator/1', ar{:});
add_line(mdl, 'Integrator/1', 'Column model/1', ar{:});
add_line(mdl, 'Column model/2', 'Analyser delay xD/1', ar{:});
add_line(mdl, 'Column model/3', 'Analyser delay xB/1', ar{:});
% Scopes and logging
add_line(mdl, 'Column model/2', 'Scope xD/1', ar{:});
add_line(mdl, 'Setpoint xD/1', 'Scope xD/2', ar{:});
add_line(mdl, 'Column model/3', 'Scope xB/1', ar{:});
add_line(mdl, 'Setpoint xB/1', 'Scope xB/2', ar{:});
add_line(mdl, 'Column model/2', 'Log xD/1', ar{:});
add_line(mdl, 'Column model/3', 'Log xB/1', ar{:});
add_line(mdl, 'Reflux L/1', 'Log L/1', ar{:});
add_line(mdl, 'Boilup V/1', 'Log V/1', ar{:});

save_system(mdl);
fprintf('Model %s.slx created and saved.\n', mdl);
end
