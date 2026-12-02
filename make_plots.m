function make_plots(p, A, CL, E)
% Draws the project figures and saves them as PNG files in ./figures.
% Blue = base PI, orange = PI + feedforward (same colours as the report).

% Figures go into a 'figures' folder next to this file (full path, so the
% result does not depend on the current folder or the MATLAB path)
fig_dir = fullfile(fileparts(mfilename('fullpath')), 'figures');
if ~isfolder(fig_dir), mkdir(fig_dir); end
blue = [0.145 0.490 0.878];   orange = [0.957 0.447 0.188];   grey = [0.4 0.4 0.4];
stages = (1:p.NT)';

%% 1. Steady-state composition profile
fig = figure('Name', 'Profile', 'Position', [50 50 420 480]);
plot(A.x, stages, '-o', 'Color', blue, 'MarkerSize', 3); hold on;
plot(A.y(1:end-1), stages(1:end-1), '--s', 'Color', orange, 'MarkerSize', 3);
yline(p.NF, ':', 'Feed stage 21', 'Color', grey);
xlabel('Mole fraction of light component [-]');
ylabel('Stage (1 = reboiler, 41 = condenser)');
legend('Liquid, x', 'Vapour, y', 'Location', 'southeast'); grid on;
save_fig(fig, fig_dir, 'profile');

%% 2. +/-1 % step tests (nonlinearity)
fig = figure('Name', '1% steps', 'Position', [80 50 760 560]);
titles = {'x_D after 1% step in L', 'x_B after 1% step in L', ...
          'x_D after 1% step in V', 'x_B after 1% step in V'};
for k = 1:4
    subplot(2, 2, k);
    if mod(k, 2) == 1, x0 = A.xD0; dx = A.xD_1pc; else, x0 = A.xB0; dx = A.xB_1pc; end
    cols = 2*ceil(k/2) - 1 + [0 1];          % +step and -step of the same input
    plot(A.t, x0 + dx(:,cols(1)), 'Color', blue); hold on;
    plot(A.t, x0 + dx(:,cols(2)), '--', 'Color', orange);
    xlim([0 800]); grid on; title(titles{k}); xlabel('Time [min]'); ylabel('Mole fraction [-]');
    legend('+1 %', '-1 %', 'Location', 'best');
end
save_fig(fig, fig_dir, 'steps_1pc');

%% 3. FOPDT fits (response per unit input)
fig = figure('Name', 'FOPDT', 'Position', [110 50 760 560]);
names = {'G_{11}: x_D / L', 'G_{12}: x_D / V', 'G_{21}: x_B / L', 'G_{22}: x_B / V'};
for k = 1:4
    subplot(2, 2, k);
    plot(A.t, A.g(:,k), 'Color', blue); hold on;
    plot(A.t, A.f(:,k), '--', 'Color', orange);
    xlim([0 1000]); grid on; title(names{k}); xlabel('Time [min]');
    ylabel('\Deltax / \Deltau [(kmol/min)^{-1}]');
    legend('Nonlinear model', 'FOPDT', 'Location', 'southeast');
end
save_fig(fig, fig_dir, 'fopdt');

%% 4. Setpoint test (base case)
fig = figure('Name', 'Setpoint test', 'Position', [140 50 600 700]);
sig = {CL.sp.xD, CL.sp.xB, CL.sp.L, CL.sp.V};
labels = {'x_D [-]', 'x_B [-]', 'L [kmol/min]', 'V [kmol/min]'};
for k = 1:4
    subplot(4, 1, k); plot(CL.sp.t, sig{k}, 'Color', blue); grid on; ylabel(labels{k});
end
subplot(4, 1, 1); title('Base case: x_D setpoint +0.001 at t = 10 min');
subplot(4, 1, 4); xlabel('Time [min]');
save_fig(fig, fig_dir, 'setpoint_test');

%% 5. Disturbance tests: compositions, both systems on the same axes
fig = figure('Name', 'Disturbances', 'Position', [170 50 1000 520]);
for i = 1:4
    for row = 1:2
        subplot(2, 4, (row-1)*4 + i); hold on;
        for k = 1:2
            r = CL.res{i,k};
            if row == 1, xs = r.xD; else, xs = r.xB; end
            if k == 1, style = {'-', 'Color', blue}; else, style = {'--', 'Color', orange}; end
            plot(r.t, xs, style{:});
        end
        if row == 1, yline(p.xD_spec, ':', 'Color', grey); ylabel('x_D [-]'); title(p.test_names{i});
        else,        yline(p.xB_spec, ':', 'Color', grey); ylabel('x_B [-]'); xlabel('Time [min]'); end
        grid on;
    end
end
legend(CL.sys_names, 'Location', 'best');
save_fig(fig, fig_dir, 'disturbances');

%% 6. Reflux and boilup for the feed-flow disturbances
fig = figure('Name', 'Flows', 'Position', [200 50 760 520]);
for i = 1:2
    for row = 1:2
        subplot(2, 2, (row-1)*2 + i); hold on;
        for k = 1:2
            r = CL.res{i,k};
            if row == 1, u = r.L; else, u = r.V; end
            if k == 1, style = {'-', 'Color', blue}; else, style = {'--', 'Color', orange}; end
            plot(r.t, u, style{:});
        end
        if row == 1, ylabel('L [kmol/min]'); title(p.test_names{i}); else, ylabel('V [kmol/min]'); xlabel('Time [min]'); end
        grid on;
    end
end
legend(CL.sys_names, 'Location', 'best');
save_fig(fig, fig_dir, 'flows');

%% 7. Energy: purity vs boilup, and duty at the tightest safe setpoints
if isempty(E), return; end
fig = figure('Name', 'Energy', 'Position', [230 50 800 360]);
subplot(1, 2, 1);
plot(E.xD_list, E.V_list, '-o', 'Color', blue); grid on;
xlabel('Distillate purity x_D [-]  (x_B = 0.01)'); ylabel('Boilup V [kmol/min]');
title('(a) Purity vs boilup');
subplot(1, 2, 2);
b = bar(E.Q, 0.55, 'FaceColor', 'flat');
b.CData = [blue; orange];
set(gca, 'XTickLabel', CL.sys_names); ylabel('Reboiler duty Q_R [kW]'); ylim([0 1.15*max(E.Q)]);
text(1:2, E.Q, compose('%.1f kW', E.Q), 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom');
title(sprintf('(b) Saving %.1f kW (%.2f %%)', E.Q(1) - E.Q(2), E.saving_pct)); grid on;
save_fig(fig, fig_dir, 'energy');
end


function save_fig(fig, fig_dir, name)
% Saves a figure as <fig_dir>/<name>.png at 300 dpi.
exportgraphics(fig, fullfile(fig_dir, [name '.png']), 'Resolution', 300);
end
