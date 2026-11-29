function X = body_to_cog_state(X_body, cog_shift)

    % Orientation
    R = rotation_matrix( ...
        X_body(4), X_body(5), X_body(6));

    % Offset from combined CoG to body origin
    offset = [0; 0; cog_shift];

    X = X_body;

    % Combined CoG position
    X(1:3) = X_body(1:3) - R*offset;

    % Combined CoG velocity
    X(7:9) = X_body(7:9) ...
        - R*cross(X_body(10:12), offset);

end
