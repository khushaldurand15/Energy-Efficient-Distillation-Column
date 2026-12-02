function ctrl = controller_design(p, A)
% IMC-based PI settings for the two loops (xD-L and xB-V) and the
% feed-flow feedforward. Uses the FOPDT models from column_analysis.

% Loop models = diagonal FOPDT elements, plus the analyser delay
K1 = A.K(1,1);  tau1 = A.tau(1,1);  theta1 = A.theta(1,1) + p.analyser_delay;   % xD / L
K2 = A.K(2,2);  tau2 = A.tau(2,2);  theta2 = A.theta(2,2) + p.analyser_delay;   % xB / V
tc = p.tau_c;

%% IMC-based PI (Rivera et al., 1986; integral time capped as in Skogestad, 2003)
%   Kc = tau / (K (tau_c + theta)),   tauI = min(tau, 4 (tau_c + theta))
ctrl.Kc1 = tau1 / (K1*(tc + theta1));   ctrl.tauI1 = min(tau1, 4*(tc + theta1));
ctrl.Kc2 = tau2 / (K2*(tc + theta2));   ctrl.tauI2 = min(tau2, 4*(tc + theta2));

fprintf('\n===== 5. IMC-based PI settings (tau_c = %g min) =====\n', tc);
fprintf('Loop        K       tau   theta+delay      Kc     tauI [min]\n');
fprintf('xD-L  %8.4f  %7.1f  %8.2f  %10.2f  %7.2f\n', K1, tau1, theta1, ctrl.Kc1, ctrl.tauI1);
fprintf('xB-V  %8.4f  %7.1f  %8.2f  %10.2f  %7.2f\n', K2, tau2, theta2, ctrl.Kc2, ctrl.tauI2);
fprintf('Simulink PI blocks (P + I/s): P1 = %.3f, I1 = %.4f;  P2 = %.3f, I2 = %.4f\n', ...
        ctrl.Kc1, ctrl.Kc1/ctrl.tauI1, ctrl.Kc2, ctrl.Kc2/ctrl.tauI2);

% Sign check: Kc must have the sign of the process gain (e = setpoint - measurement)
if sign(ctrl.Kc1) ~= sign(K1) || sign(ctrl.Kc2) ~= sign(K2)
    warning('Controller sign does not match the process gain.');
end

% Effect of tau_c on loop 1, and the Ziegler-Nichols gain for comparison
fprintf('tau_c [min]:  '); fprintf('%7g', [1 2 3 5 10]); fprintf('\n');
fprintf('Kc1:          '); fprintf('%7.1f', tau1 ./ (K1*([1 2 3 5 10] + theta1))); fprintf('\n');
Kc1_ZN = 0.9*tau1/(K1*theta1);
fprintf('Ziegler-Nichols Kc1 = %.1f (%.1f times the IMC gain)\n', Kc1_ZN, Kc1_ZN/ctrl.Kc1);

%% Feedforward from the measured feed flow
% With constant molar overflow, keeping L/F and V/F constant keeps xD and xB
% constant:  dL_ff = (L0/F0) dF,   dV_ff = (V0/F0) dF / (tau_ff s + 1).
% The lag is the time the extra feed liquid needs to reach the reboiler:
% 20 trays below the feed x 0.063 min = 1.26 min.
ctrl.ff_gain_L = p.L0/p.F0;
ctrl.ff_gain_V = p.V0/p.F0;
ctrl.tau_ff    = (p.NF - 1)*p.tauL;
fprintf('Feedforward: dL = %.3f dF,  dV = %.3f dF / (%.2f s + 1)\n', ...
        ctrl.ff_gain_L, ctrl.ff_gain_V, ctrl.tau_ff);
end
