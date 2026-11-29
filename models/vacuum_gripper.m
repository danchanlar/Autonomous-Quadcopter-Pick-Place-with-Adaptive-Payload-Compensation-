
function [G, F_vac, F_required, margin, failed] = ...
    vacuum_gripper(G, command, contact, supported, ...
                   payload_mass, acceleration, ...
                   eta, dt, P)

    failed = false;

    % Vacuum pressure target
    if command && (contact || G.attached)

        pressure_target = P.delta_pressure;
        tau = P.vacuum_tau_on;

    else

        pressure_target = 0;
        tau = P.vacuum_tau_off;

    end

    % Exact discrete first-order pressure response
    G.pressure = pressure_target ...
        + (G.pressure - pressure_target) ...
        * exp(-dt/tau);

    % Pressure bounds
    G.pressure = max(0, ...
        min(G.pressure, P.delta_pressure));

    % Effective suction force
    F_vac = P.vacuum_efficiency ...
            * G.pressure * P.cup_area;

    % Body-to-world rotation matrix
    R = rotation_matrix(eta(1), ...
                        eta(2), eta(3));

    % Required payload force in world frame
    F_world = payload_mass * ...
        (acceleration(:) + [0; 0; P.g]);

    % Required payload force in body frame
    F_body = R' * F_world;

    % Normal tensile force
    F_normal = max(0, F_body(3));

    % Shear force
    F_shear = norm(F_body(1:2));

    % Approximate combined physical load
    F_load = F_normal ...
             + F_shear / P.gripper_friction;

    % Design holding force with safety factor
    F_required = P.safety_factor * F_load;

    % Holding force margin
    margin = F_vac - F_required;

    % Attachment and release logic
    if G.attached

        % Intended release on a supporting surface
        if ~command && supported

            G.attached = false;

        % Physical holding-force failure
        elseif F_vac < F_load && ~supported

            G.attached = false;
            failed = true;

        end

    elseif command && contact && supported

        % Attach only with sufficient vacuum
        % and adequate design holding force
        if G.pressure >= P.vacuum_attach_pressure ...
                && margin >= 0

            G.attached = true;

        end

    end

end

