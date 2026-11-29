
function eta_dot = euler_kinematics(phi, theta, omega)

    % Avoid Euler-angle singularity
    if abs(cos(theta)) < 1e-6
        error('Euler-angle singularity detected');
    end

    W = [1, sin(phi)*tan(theta), cos(phi)*tan(theta);
         0, cos(phi), -sin(phi);
         0, sin(phi)/cos(theta), cos(phi)/cos(theta)];

    % Euler-angle derivatives
    eta_dot = W * omega;

end

