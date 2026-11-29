
function [m_hat, P_cov] = mass_estimator_rls( ...
    T, az, phi, theta, m_hat, P_cov, P)

    % Regression variables
    y = T * cos(phi) * cos(theta);
    h = az + P.g;

    % RLS gain
    K = (P_cov * h) / ...
        (P.lambda + h^2 * P_cov);

    % Prediction error
    error = y - h * m_hat;

    % Update estimated mass
    m_hat = m_hat + K * error;

    % Update covariance
    P_cov = (1 - K * h) * P_cov / P.lambda;

    % Enforce physical mass bounds
    m_hat = max(P.m_min, min(m_hat, P.m_max));

end

