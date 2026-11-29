
function J_hat = inertia_estimator(m_hat, P)

    % Estimated payload mass
    payload_hat = m_hat - P.mass;

    % Physical payload bounds
    payload_hat = max(P.payload_min, ...
                      min(payload_hat, P.payload_max));

    % Estimated total mass
    total_mass_hat = P.mass + payload_hat;

    % Payload geometry
    d = P.payload_distance;

    % Estimated reduced mass
    mu_hat = P.mass * payload_hat ...
             / total_mass_hat;

    % Estimated additional inertia
    J_payload_hat = diag( ...
        [mu_hat*d^2, mu_hat*d^2, 0]);

    % Estimated total inertia
    J_hat = P.J + J_payload_hat;

end

