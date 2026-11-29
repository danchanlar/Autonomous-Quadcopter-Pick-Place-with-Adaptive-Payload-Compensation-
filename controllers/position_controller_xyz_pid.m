function [T,eta_ref,I,D] = position_controller_xyz_pid( ...
    X,pos_ref,vel_ref,acc_ref,yaw_ref,m_control,I,motor_saturated_prev,P)
% Full XYZ PID, with bounded conditional integration.
ep = pos_ref(:)-X(1:3);
ev = vel_ref(:)-X(7:9);
ki = P.Ki_pos(:);
a_pd = acc_ref(:)+P.Kp_pos(:).*ep+P.Kd_pos(:).*ev;
old = a_pd+ki.*I;
trial = max(-P.integral_limit(:),min(P.integral_limit(:),I+P.dt*ep));
new = a_pd+ki.*trial;
% Vertical feasible range includes thrust constraint at current tilt.
c = max(cos(X(4))*cos(X(5)),0.2);
lo = max(-P.max_acc_z,P.Tmin*c/m_control-P.g);
hi = min(P.max_acc_z,P.Tmax*c/m_control-P.g);
if lo > hi, lo = -P.max_acc_z; hi = P.max_acc_z; end
if ~motor_saturated_prev
    if (new(3)>=lo && new(3)<=hi) || ...
       abs(new(3)-min(hi,max(lo,new(3)))) < abs(old(3)-min(hi,max(lo,old(3))))
        I(3)=trial(3);
    end
    az = min(hi,max(lo,a_pd(3)+ki(3)*I(3)));
    lim = max(0,min(P.max_acc_xy,(P.g+az)*tan(P.max_tilt)));
    if norm(new(1:2)) <= lim || norm(new(1:2)) < norm(old(1:2))
        I(1:2)=trial(1:2);
    end
end
% Reuse exactly the project's PD thrust/attitude mapping and limits.
[T,eta_ref] = position_controller(X,pos_ref,vel_ref, ...
    acc_ref(:)+ki.*I,yaw_ref,m_control,P);
D.thrust_saturated = T <= P.Tmin+1e-9 || T >= P.Tmax-1e-9;
end
