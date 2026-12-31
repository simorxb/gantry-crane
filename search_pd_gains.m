%SEARCH_PD_GAINS  Fastest cart PD that keeps the load inside the spec.
%
% Grid search on the nonlinear ODE (no force limit). For each Kp, Kd:
% load overshoot must stay below band, and the time for the load to stay
% within +/- band of x_ref is minimized. A coarse grid covers the whole
% range, a fine grid refines around the best coarse point. The fine grid is
% wide because settling time is nearly flat along a ridge in Kp and Kd.
%
% The gains used in crane_pd_params.m are not the optimum: it sits on the
% overshoot limit, so they are backed off slightly for margin.
%
% Exports images/pd_grid_search.png: settling time over both grids, with the
% pairs above the overshoot limit greyed out.

clearvars;
close all;

thisDir = fileparts(mfilename('fullpath'));
cd(thisDir);

crane_pd_params;
t_search = 20;   % long enough to rank candidates [s]

%% Coarse grid, then fine grid around the best point
[Kp_c, Kd_c] = meshgrid(1:0.5:15, 0:2:40);
[os_c, ts_c] = evaluateGains(Kp_c, Kd_c, M, m, L, b, c, g, x_ref, band, t_search);
[Kp1, Kd1] = pickBest(Kp_c, Kd_c, os_c, ts_c, band);

[Kp_f, Kd_f] = meshgrid(max(Kp1 + (-1.5:0.1:1.5), 0), max(Kd1 + (-4.5:0.25:4.5), 0));
[os_f, ts_f] = evaluateGains(Kp_f, Kd_f, M, m, L, b, c, g, x_ref, band, t_search);
[Kp_best, Kd_best, os_best, ts_best] = pickBest(Kp_f, Kd_f, os_f, ts_f, band);

[os_used, ts_used] = evaluateGains(Kp, Kd, M, m, L, b, c, g, x_ref, band, t_stop);

fprintf('Coarse best:  Kp %.2f, Kd %.2f\n', Kp1, Kd1);
fprintf('Fastest:      Kp %.2f, Kd %.2f: overshoot %.1f cm, settled in %.2f s\n', ...
    Kp_best, Kd_best, 100 * os_best, ts_best);
fprintf('Used (margin): Kp %.2f, Kd %.2f: overshoot %.1f cm, settled in %.2f s\n', ...
    Kp, Kd, 100 * os_used, ts_used);

%% Figure: settling time over the coarse and the fine grid
imgDir = fullfile(thisDir, 'images');
if ~exist(imgDir, 'dir')
    mkdir(imgDir);
end
fontSize = 22;
fig = figure('Name', 'Gantry crane: PD grid search', 'Color', 'w', 'Position', [50 50 1500 900]);
tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'loose');

ax1 = nexttile;
plotGrid(ax1, Kp_c, Kd_c, os_c, ts_c, band, t_search);
rectangle('Position', [Kp_f(1), Kd_f(1), Kp_f(end) - Kp_f(1), Kd_f(end) - Kd_f(1)], ...
    'LineWidth', 2.5);
text(10.5, 8, sprintf('overshoot > %.0f cm', 100 * band), ...
    'FontSize', fontSize, 'HorizontalAlignment', 'center');
text(4, 36, sprintf('not settled\nin %.0f s', t_search), ...
    'FontSize', fontSize, 'HorizontalAlignment', 'center');
title('Coarse grid');

ax2 = nexttile;
plotGrid(ax2, Kp_f, Kd_f, os_f, ts_f, band, t_search);
h_best = plot(Kp_best, Kd_best, 'o', 'MarkerSize', 14, 'LineWidth', 2, ...
    'MarkerFaceColor', 'w', 'MarkerEdgeColor', 'k');
h_used = plot(Kp, Kd, 'd', 'MarkerSize', 14, 'LineWidth', 2, ...
    'MarkerFaceColor', [0.93 0.41 0.13], 'MarkerEdgeColor', 'k');
title('Fine grid (box on the left)');

lg = legend([h_best, h_used], ...
    sprintf('fastest: K_p = %.1f, K_d = %.1f', Kp_best, Kd_best), ...
    sprintf('used: K_p = %.1f, K_d = %.0f', Kp, Kd), 'Orientation', 'horizontal');
lg.Layout.Tile = 'south';
cb = colorbar(ax2);
cb.Layout.Tile = 'east';
cb.Label.String = sprintf('time to stay within \\pm%.0f cm [s]', 100 * band);
xlabel([ax1, ax2], 'K_p [N/m]');
ylabel(ax1, 'K_d [N s/m]');
set([ax1, ax2, lg, cb], 'FontSize', fontSize);
exportgraphics(fig, fullfile(imgDir, 'pd_grid_search.png'), 'Resolution', 150);

function [os, ts] = evaluateGains(Kp, Kd, M, m, L, b, c, g, x_ref, band, t_stop)
    os = zeros(size(Kp));
    ts = zeros(size(Kp));
    for k = 1:numel(Kp)
        force = @(t, x, v) Kp(k) * (x_ref - x) - Kd(k) * v;
        [t, ~, x, ~, theta_deg] = crane_reference_ode( ...
            M=M, m=m, L=L, b=b, c=c, g=g, t_stop=t_stop, force=force);
        [os(k), ts(k)] = crane_load_metrics(t, x + L * sind(theta_deg), x_ref, band);
    end
end

function [Kp_best, Kd_best, os_best, ts_best] = pickBest(Kp, Kd, os, ts, band)
    ts(os > band) = NaN;              % outside the overshoot limit
    [ts_best, k] = min(ts(:));        % min ignores NaN
    if isnan(ts_best)
        error('No gains in this grid meet the specification.');
    end
    Kp_best = Kp(k);
    Kd_best = Kd(k);
    os_best = os(k);
end

function plotGrid(ax, Kp, Kd, os, ts, band, t_search)
    % Settling time as color (dark = fast). Grey: overshoot above band.
    % White: overshoot within band, but not settled within t_search.
    too_far = os > band;
    ts(too_far) = NaN;
    background = repmat(1 - 0.18 * too_far, 1, 1, 3);
    image(ax, Kp(1, :), Kd(:, 1), background);
    hold(ax, 'on');
    imagesc(ax, Kp(1, :), Kd(:, 1), ts, 'AlphaData', ~isnan(ts));
    blues = [14 61 126; 35 112 205; 81 156 237; 157 200 247; 204 227 253] / 255;
    colormap(ax, interp1(linspace(0, 1, 5), blues, linspace(0, 1, 256)));
    clim(ax, [6, t_search]);
    set(ax, 'YDir', 'normal', 'Layer', 'top', 'Box', 'on');
    axis(ax, 'tight');
end
