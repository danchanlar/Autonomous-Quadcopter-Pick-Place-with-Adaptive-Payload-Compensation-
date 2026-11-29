
function az = vertical_dynamics(T, m_true, F_ext, P)

    % Newton's second law
    az = (T + F_ext) / m_true - P.g;

end

