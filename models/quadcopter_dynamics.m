
function X_dot = quadcopter_dynamics( ...
    X, T, tau, m, J, F_ext, tau_ext, P)

    % Extract Euler angles
    phi   = X(4);
    theta = X(5);
    psi   = X(6);

    % World-frame linear velocity
    v = X(7:9);

    % Body-frame angular velocity
    omega = X(10:12);

    % Body-to-world transformation
    R = rotation_matrix(phi, theta, psi);

    % Position derivatives
    pos_dot = v;

    % Euler-angle derivatives
    eta_dot = euler_kinematics(phi, theta, omega);

    % Thrust in the body frame
    F_thrust = [0; 0; T];

    % Gravity acceleration
    gravity = [0; 0; P.g];

    % Translational dynamics
    v_dot = (R * F_thrust + F_ext) / m ...
            - gravity;

    % Rotational dynamics
    omega_dot = J \ ...
        (tau + tau_ext - cross(omega, J * omega));

    % Complete state derivative
    X_dot = [pos_dot;
             eta_dot;
             v_dot;
             omega_dot];

end

