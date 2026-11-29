function P = parameters()

    % Physical constants
    P.g = 9.81;

    % Quadcopter parameters
    P.mass = 1.2;
    P.arm_length = 0.25;

    P.Ix = 0.02;
    P.Iy = 0.02;
    P.Iz = 0.04;

    P.J = diag([P.Ix, P.Iy, P.Iz]);

    % Thrust limits
    P.Tmin = 0;
    P.Tmax = 30;

    % Payload estimation bounds
    P.payload_min = 0;
    P.payload_max = 0.5;

    % Vacuum gripper
    P.cup_diameter = 0.03;
    P.delta_pressure = 40000;
    P.safety_factor = 3;

    P.cup_area = pi * P.cup_diameter^2 / 4;
    P.vacuum_force = P.delta_pressure * P.cup_area;

    % RLS estimator
    P.m_hat_initial = P.mass;
    P.RLS_P0 = 1;
    P.lambda = 0.98;

    P.m_min = P.mass + P.payload_min;
    P.m_max = P.mass + P.payload_max;

    % Adaptive altitude controller
    P.Kp_z = 8;
    P.Kd_z = 5;

    % Simulation parameters
    P.dt = 0.01;
    P.sim_time = 30;

        % Payload geometry
    P.payload_distance = 0.15;

    % Motor coefficients
    P.kf = 1.0e-5;
    P.km = 1.5e-7;

    % Maximum motor angular velocity
    P.omega_max = sqrt(P.Tmax / (4 * P.kf));

    % Attitude controller gains
    P.Kp_att = [16; 16; 9];
    P.Kd_att = [8; 8; 6];

    % Maximum desired tilt
    P.max_tilt = 25*pi/180;

        % 3D position controller gains
    P.Kp_pos = [1.5; 1.5; 8];
    P.Kd_pos = [2.5; 2.5; 5];

    % Horizontal acceleration limit
    P.max_acc_xy = 2.0;

    % Vertical acceleration limit
    P.max_acc_z = 3.0;

        % Dynamic vacuum gripper parameters
    P.vacuum_tau_on = 0.30;
    P.vacuum_tau_off = 0.15;

    P.vacuum_attach_pressure = 25000;

    P.vacuum_efficiency = 0.80;
    P.gripper_friction = 0.60;

    % Future contact detection parameters
    P.contact_pos_tol = 0.02;
    P.contact_vel_tol = 0.05;
    P.contact_angle_tol = 5*pi/180;

    % Vacuum gripper geometry
    P.cup_offset = 0.10;

    % Payload dimensions
    P.object_length = 0.10;
    P.object_width = 0.10;
    P.object_height = 0.10;

        % Autonomous mission parameters
    P.mission_pos_tol = 0.025;
    P.mission_vel_tol = 0.05;

    P.mission_settle_time = 0.5;
    P.mission_timeout = 20;

    P.grip_timeout = 5;
    P.release_timeout = 5;

    P.estimation_wait = 3.0;
    P.mass_stability_tol = 0.01;

    P.release_pressure = 1000;

    % Mission coordinates
    P.home = [0; 0; 2];

    P.pickup_top = [2; 1; 0.9];
    P.delivery_top = [5; -2; 0.9];

    P.transport_altitude = 3;

end
