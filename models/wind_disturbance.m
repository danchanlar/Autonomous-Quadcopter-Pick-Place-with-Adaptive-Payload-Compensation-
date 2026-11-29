
function F_ext = wind_disturbance(t, amplitude)

    % Slowly varying horizontal disturbance
    Fx = 0.45 + 0.25*sin(2*pi*0.20*t);

    Fy = 0.25*sin(2*pi*0.13*t + pi/4);

    % Smooth intermittent gusts
    gust1 = exp(-((t-18)/1.5)^2);
    gust2 = exp(-((t-29)/2.0)^2);
    gust3 = exp(-((t-37)/1.5)^2);

    Fx = Fx + 0.35*gust1 - 0.40*gust2;
    Fy = Fy + 0.40*gust2 + 0.30*gust3;

    % Horizontal force vector
    F = [Fx; Fy; 0];

    % Limit normalised disturbance magnitude
    if norm(F) > 1

        F = F/norm(F);

    end

    % Scale disturbance
    F_ext = amplitude*F;

end

