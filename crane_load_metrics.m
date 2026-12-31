function [overshoot, t_settle] = crane_load_metrics(t, x_load, x_ref, band)
%CRANE_LOAD_METRICS  Load overshoot and settling time for a cart move.
%
% overshoot: how far the load goes past x_ref [m], 0 if it never does.
% t_settle:  time after which the load stays within +/- band of x_ref [s],
%            NaN if it is still outside at the end of the simulation.

    overshoot = max(0, max(x_load) - x_ref);

    last_out = find(abs(x_load - x_ref) > band, 1, 'last');
    if isempty(last_out)
        t_settle = t(1);
    elseif last_out == numel(t)
        t_settle = NaN;
    else
        t_settle = t(last_out + 1);
    end
end
