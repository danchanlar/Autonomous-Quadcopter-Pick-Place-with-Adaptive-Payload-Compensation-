
function [pos_ref, vel_ref, acc_ref] = ...
    trajectory_generator(t, t_start, t_end, p_start, p_end)

    % Convert positions to column vectors
    p_start = p_start(:);
    p_end = p_end(:);

    % Trajectory duration
    T = t_end - t_start;

    if T <= 0
        error('Invalid trajectory duration');
    end

    % Before trajectory starts
    if t <= t_start

        pos_ref = p_start;
        vel_ref = zeros(3,1);
        acc_ref = zeros(3,1);

        return;

    end

    % After trajectory ends
    if t >= t_end

        pos_ref = p_end;
        vel_ref = zeros(3,1);
        acc_ref = zeros(3,1);

        return;

    end

    % Normalised time
    s = (t - t_start) / T;

    % Position displacement
    dp = p_end - p_start;

    % Quintic polynomial
    h = 10*s^3 - 15*s^4 + 6*s^5;

    % First derivative
    dh = (30*s^2 - 60*s^3 + 30*s^4) / T;

    % Second derivative
    ddh = (60*s - 180*s^2 + 120*s^3) / T^2;

    % Desired trajectory
    pos_ref = p_start + dp*h;

    vel_ref = dp*dh;

    acc_ref = dp*ddh;

end

