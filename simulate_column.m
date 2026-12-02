function r = simulate_column(p, ctrl, op, test, run_model)
% Runs column_control.slx for one case and returns the logged signals.
%   op   operating point: state0, L0, V0, xD0, xB0 (setpoints = xD0, xB0)
%   test changes from nominal, any of:
%        ff_on  (0 = base PI, 1 = PI + feedforward)
%        dF, dzF        fractional step in feed flow / feed composition
%        dxD_sp, dxB_sp step in the setpoints [mole fraction]
%        eL, eV         actuator errors (e.g. -0.2 = delivers 20 % less change)
%   run_model = false only writes the variables to the workspace
%               (used before building the model or opening it by hand).
% The Simulink blocks read their values from the base workspace.

if nargin < 4, test = struct(); end
if nargin < 5, run_model = true; end

% Defaults: base case, no disturbance, perfect actuators
v = struct('ff_on', 0, 'dF', 0, 'dzF', 0, 'dxD_sp', 0, 'dxB_sp', 0, 'eL', 0, 'eV', 0);
names = fieldnames(test);
for i = 1:numel(names)
    v.(names{i}) = test.(names{i});
end

% Operating point, controller settings and test timing
v.state0 = op.state0;   v.L0 = op.L0;   v.V0 = op.V0;   v.xD0 = op.xD0;   v.xB0 = op.xB0;
v.F0 = p.F0;   v.zF0 = p.zF0;
v.Kc1 = ctrl.Kc1;   v.tauI1 = ctrl.tauI1;   v.Kc2 = ctrl.Kc2;   v.tauI2 = ctrl.tauI2;
v.dL_max = p.limit_fraction*op.L0;   v.dV_max = p.limit_fraction*op.V0;
v.tau_ff = ctrl.tau_ff;   v.analyser_delay = p.analyser_delay;
v.t_sp = p.t_step;   v.t_dist = p.t_step;   v.t_end = p.t_end;

names = fieldnames(v);
for i = 1:numel(names)
    assignin('base', names{i}, v.(names{i}));
end

if ~run_model
    r = [];
    return
end
out = sim(p.model_name);
r.t  = out.xD_sim.Time;
r.xD = out.xD_sim.Data;   r.xB = out.xB_sim.Data;
r.L  = out.L_sim.Data;    r.V  = out.V_sim.Data;
end
