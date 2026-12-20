function [xd, yd] = Desired_Trajectory(u)
% Three positions P1 -> P2 -> P3 -> P1. The robot stays 4 s at each
% position and moves to the next one in 0.3 s (a fast, step-like move).
% u = time (s). y points DOWN in this model: a point above the base has y < 0.
    P  = [0.3 -1.7;      % P1 = [x y]
          1.2 -1.0;      % P2
          0.6 -1.0];     % P3
    Th = 4;              % time spent at each position (s)
    Tm = 0.3;            % duration of each move (s)

    k  = floor(u / Th);          % number of the current position (0, 1, 2, ...)
    ts = u - k * Th;             % time since the start of this position
    i1 = mod(k, 3) + 1;          % target position
    i0 = mod(k - 1, 3) + 1;      % previous position
    if k == 0 || ts >= Tm
        s = 1;                   % arrived: stay on the target
    else
        tau = ts / Tm;
        s = 10*tau^3 - 15*tau^4 + 6*tau^5;    % smooth 0 -> 1
    end
    xd = P(i0, 1) + s * (P(i1, 1) - P(i0, 1));
    yd = P(i0, 2) + s * (P(i1, 2) - P(i0, 2));
end
