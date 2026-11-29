
function [m, J, cog_shift] = payload_model( ...
    payload_mass, attached, P)

    % Effective attached payload mass
    mp = attached * payload_mass;

    % Total system mass
    m = P.mass + mp;

    % Distance between centres of gravity
    d = P.payload_distance;

    % Combined centre-of-gravity displacement
    cog_shift = mp * d / m;

    % Reduced mass
    mu = P.mass * mp / m;

    % Additional inertia
    J_payload = diag([mu*d^2, mu*d^2, 0]);

    % Combined inertia about system CoG
    J = P.J + J_payload;

end

