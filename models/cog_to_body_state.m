function X_body = cog_to_body_state(X, cog_shift)

    % Orientation
    R = rotation_matrix(X(4), X(5), X(6));

    % Offset from combined CoG to drone body origin
    offset = [0; 0; cog_shift];

    % Preserve the other state variables
    X_body = X;

    % Body-origin position
    X_body(1:3) = X(1:3) + R*offset;

    % Body-origin velocity
    X_body(7:9) = X(7:9) ...
        + R*cross(X(10:12), offset);

end
