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

clearvars;
crane_pd_params;
t_search = 20;   % long enough to rank candidates [s]

%% Coarse grid, then fine grid around the best point
[Kp_c, Kd_c] = meshgrid(1:0.5:15, 0:2:40);
[os_c, ts_c] = evaluateGains(Kp_c, Kd_c, M, m, L, b, c, g, x_ref, band, t_search);
[Kp1, Kd1] = pickBest(Kp_c, Kd_c, os_c, ts_c, band);

[Kp_f, Kd_f] = meshgrid(max(Kp1 + (-1:0.1:1), 0), max(Kd1 + (-3:0.25:3), 0));
[os_f, ts_f] = evaluateGains(Kp_f, Kd_f, M, m, L, b, c, g, x_ref, band, t_search);
[Kp_best, Kd_best, os_best, ts_best] = pickBest(Kp_f, Kd_f, os_f, ts_f, band);

[os_used, ts_used] = evaluateGains(Kp, Kd, M, m, L, b, c, g, x_ref, band, t_stop);

fprintf('Coarse best:  Kp %.2f, Kd %.2f\n', Kp1, Kd1);
fprintf('Fastest:      Kp %.2f, Kd %.2f: overshoot %.1f cm, settled in %.2f s\n', ...
    Kp_best, Kd_best, 100 * os_best, ts_best);
fprintf('Used (margin): Kp %.2f, Kd %.2f: overshoot %.1f cm, settled in %.2f s\n', ...
    Kp, Kd, 100 * os_used, ts_used);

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
