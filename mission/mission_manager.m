function [M, pos_ref, vel_ref, acc_ref, ...
          pump_command] = mission_manager( ...
          M, X_body, G, contact, supported, ...
          mass_stable, failed, t, P)

    % Current measured state
    pos = X_body(1:3);
    vel = X_body(7:9);

    % Mission waypoints
    pickup = P.pickup_top ...
             + [0;0;P.cup_offset];

    delivery = P.delivery_top ...
               + [0;0;P.cup_offset];

    above_pickup = [pickup(1:2); 2];

    lift = [pickup(1:2);
            P.transport_altitude];

    above_delivery = [delivery(1:2);
                      P.transport_altitude];

    % Default references
    pos_ref = M.target;
    vel_ref = zeros(3,1);
    acc_ref = zeros(3,1);

    pump_command = false;

    % Time in current state
    elapsed = t - M.t_enter;

    % Unexpected detachment
    if failed

        M.state = 'ABORT';
        M.target = pos;
        M.reason = 'Unexpected payload detachment';

    end

    % General state timeout
    if elapsed > P.mission_timeout ...
            && ~strcmp(M.state,'DONE') ...
            && ~strcmp(M.state,'ABORT')

        M.reason = ['Timeout in ', M.state];
        M.state = 'ABORT';
        M.target = pos;

    end

    % Check target convergence
    reached = norm(pos-M.target) ...
              <= P.mission_pos_tol ...
              && norm(vel) <= P.mission_vel_tol;

    if reached

        M.settle = M.settle + P.dt;

    else

        M.settle = 0;

    end

    settled = M.settle >= P.mission_settle_time;

    next_state = '';
    next_target = M.target;
    next_duration = 0;

    switch M.state

        case 'HOVER'

            if settled

                next_state = 'APPROACH';
                next_target = above_pickup;
                next_duration = 5;

            end

        case 'APPROACH'

            if settled && elapsed >= M.duration

                next_state = 'DESCEND_PICKUP';
                next_target = pickup;
                next_duration = 4;

            end

        case 'DESCEND_PICKUP'

            if contact && settled ...
                    && elapsed >= M.duration

                next_state = 'GRIP';
                next_target = pickup;

            end

        case 'GRIP'

            pump_command = true;

            % Confirm attachment and vacuum reserve
            if G.attached && G.pressure >= 35000

                next_state = 'LIFT';
                next_target = lift;
                next_duration = 6;

            elseif elapsed > P.grip_timeout

                M.state = 'ABORT';
                M.reason = 'Attachment timeout';

            end

        case 'LIFT'

            pump_command = true;

            if settled && elapsed >= M.duration

                next_state = 'ESTIMATE';
                next_target = lift;

            end

        case 'ESTIMATE'

            pump_command = true;

            if elapsed >= P.estimation_wait ...
                    && mass_stable ...
                    && G.attached ...
                    && G.pressure >= 35000 ...
                    && settled

                next_state = 'TRANSPORT';
                next_target = above_delivery;
                next_duration = 7;

            end

        case 'TRANSPORT'

            pump_command = true;

            if settled && elapsed >= M.duration

                next_state = 'DESCEND_DELIVERY';
                next_target = delivery;
                next_duration = 6;

            end

        case 'DESCEND_DELIVERY'

            pump_command = true;

            if settled && supported ...
                    && elapsed >= M.duration

                next_state = 'RELEASE';
                next_target = delivery;

            end

        case 'RELEASE'

            pump_command = false;

            if ~G.attached ...
                    && G.pressure <= P.release_pressure

                next_state = 'ASCEND';
                next_target = above_delivery;
                next_duration = 5;

            elseif elapsed > P.release_timeout

                M.state = 'ABORT';
                M.reason = 'Release timeout';

            end

        case 'ASCEND'

            if settled && elapsed >= M.duration

                next_state = 'RETURN';
                next_target = P.home;
                next_duration = 8;

            end

        case 'RETURN'

            if settled && elapsed >= M.duration

                next_state = 'FINAL_HOVER';
                next_target = P.home;

            end

        case 'FINAL_HOVER'

            if settled && elapsed >= 2

                next_state = 'DONE';
                next_target = P.home;

            end

        case 'DONE'

            pos_ref = P.home;

        case 'ABORT'

            pos_ref = pos;

            % Do not deliberately release a suspended load
            pump_command = G.attached;

    end

    % Apply state transition
    if ~isempty(next_state)

        M.state = next_state;
        M.t_enter = t;

        M.start = pos;
        M.target = next_target;

        M.duration = next_duration;
        M.settle = 0;

        fprintf('t = %6.2f s: %s\n', t, M.state);

    end

    % Generate reference for current mission state
    if M.duration > 0 ...
            && ~strcmp(M.state,'ABORT')

        [pos_ref,vel_ref,acc_ref] = ...
            trajectory_generator( ...
                t,M.t_enter, ...
                M.t_enter+M.duration, ...
                M.start,M.target);

    else

        pos_ref = M.target;
        vel_ref = zeros(3,1);
        acc_ref = zeros(3,1);

    end

    % Pump command consistent with current state
    carrying_states = {
        'GRIP',
        'LIFT',
        'ESTIMATE',
        'TRANSPORT',
        'DESCEND_DELIVERY'
    };

    pump_command = any(strcmp( ...
        M.state, carrying_states));

    if strcmp(M.state,'ABORT')

        pos_ref = pos;
        vel_ref = zeros(3,1);
        acc_ref = zeros(3,1);

        pump_command = G.attached;

    end

end
