%RUN_PD_RESPONSE  Cart PD on the gantry crane: 3 m move, Multibody vs ODE.
%
% Uses crane_pd.slx, which references the same plant file (crane_plant.slx)
% as the open-loop model. Runs the nominal rope and a 3 m rope with the same
% gains, checks both against crane_reference_ode, prints overshoot, settling
% time and peak force, and exports a figure to images/.

clearvars;
close all;

thisDir = fileparts(mfilename('fullpath'));
cd(thisDir);

crane_pd_params;
ropes = [L, 3];  % nominal rope, then a longer one with the same gains [m]

open_system(model_name);
force = @(t, x, v) Kp * (x_ref - x) - Kd * v;
res = struct([]);

for k = 1:numel(ropes)
    %% Simscape Multibody
    L = ropes(k);   % the model reads L from the base workspace
    simOut = sim(model_name, 'ReturnWorkspaceOutputs', 'on');
    t = simOut.x_ts.Time;
    x = simOut.x_ts.Data(:);
    x_load = simOut.x_load_ts.Data(:);
    F = simOut.F_ts.Data(:);

    %% Reference ODE
    [t_ode, ~, x_ode, ~, th_ode_deg] = crane_reference_ode( ...
        M=M, m=m, L=L, b=b, c=c, g=g, t_stop=t_stop, force=force);
    x_load_ode = x_ode + L * sind(th_ode_deg);
    d_max = max(abs(x_load - interp1(t_ode, x_load_ode, t)));

    [overshoot, t_settle] = crane_load_metrics(t, x_load, x_ref, band);
    fprintf(['Rope %.0f m: load overshoot %.1f cm, within +/-%.0f cm after %.2f s, ' ...
        'peak force %.1f N, max |Simscape - ODE| on load %.1e m\n'], ...
        L, 100 * overshoot, 100 * band, t_settle, max(abs(F)), d_max);

    res(k).t = t; res(k).x = x; res(k).x_load = x_load; res(k).F = F;
end
L = ropes(1);

%% Figure: load position (full and zoomed on the band), cart position, force
imgDir = fullfile(thisDir, 'images');
if ~exist(imgDir, 'dir')
    mkdir(imgDir);
end
fontSize = 16;
fig = figure('Name', 'Gantry crane: cart PD', 'Color', 'w', 'Position', [100 100 1400 1000]);
tl = tiledlayout(4, 1, 'TileSpacing', 'compact', 'Padding', 'loose');
title(tl, sprintf('Cart PD, %.0f m move: K_p = %.1f N/m, K_d = %.0f N s/m', x_ref, Kp, Kd), ...
    'FontSize', fontSize + 2);
names = {'x_load', 'x_load', 'x', 'F'};
labels = {'load [m]', 'load, zoom [m]', 'cart [m]', 'F [N]'};
limits = {[0 3.5], x_ref + 3 * [-band band], [0 3.5], [-5 15]};
for i = 1:4
    nexttile;
    plot(res(1).t, res(1).(names{i}), 'b-', 'LineWidth', 2); hold on;
    plot(res(2).t, res(2).(names{i}), 'r--', 'LineWidth', 2);
    if i <= 2
        yline(x_ref + [-band band], 'k:', 'LineWidth', 1.5);
    end
    if i == 1
        lg = legend(sprintf('%.0f m rope', ropes(1)), sprintf('%.0f m rope', ropes(2)), ...
            sprintf('\\pm%.0f cm', 100 * band));
        lg.Layout.Tile = 'east';
    end
    ylabel(labels{i});
    ylim(limits{i});
    grid on;
end
xlabel('t [s]');
set(findall(fig, 'Type', 'axes'), 'FontSize', fontSize);
linkaxes(findall(fig, 'Type', 'axes'), 'x');
xlim([0 20]);
exportgraphics(fig, fullfile(imgDir, 'pd_response.png'), 'Resolution', 150);
