
function R = rotation_matrix(phi, theta, psi)

    % Rotation about X-axis
    Rx = [1, 0, 0;
          0, cos(phi), -sin(phi);
          0, sin(phi), cos(phi)];

    % Rotation about Y-axis
    Ry = [cos(theta), 0, sin(theta);
          0, 1, 0;
          -sin(theta), 0, cos(theta)];

    % Rotation about Z-axis
    Rz = [cos(psi), -sin(psi), 0;
          sin(psi), cos(psi), 0;
          0, 0, 1];

    % Body-to-world rotation matrix
    R = Rz * Ry * Rx;

end

