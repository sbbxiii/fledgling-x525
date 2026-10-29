function [T, b3d, xi] = positionControl(pRef, vRef, aRef, p, v, R, xi, intEnable, Pc)
%POSITIONCONTROL  Outer-loop PID that outputs the desired thrust vector.
%   F_des = m (Kp e_p + Kd e_v + Ki int(e_p) + a_ref + g e3)
%   b3d   = F_des/|F_des|    desired body z-axis (world frame)
%   T     = F_des . (R e3)   collective thrust along the current body z
%   xi is the integral state (held by the caller), updated at Pc.Ts.
c  = Pc.ctrl;
ep = pRef - p;
ev = vRef - v;
if intEnable > 0
    xi = min(max(xi + ep*Pc.Ts, -c.iMax(:)), c.iMax(:));
end
F = Pc.m*(c.Kp*ep + c.Kd*ev + c.Ki*xi + aRef + [0; 0; Pc.g]);

% Tilt limit: keep the horizontal part inside the max-tilt cone
F(3) = max(F(3), 0.2*Pc.m*Pc.g);
h = norm(F(1:2)); hMax = F(3)*tan(c.maxTilt);
if h > hMax
    F(1:2) = F(1:2)*hMax/h;
end
b3d = F/norm(F);
T   = max(F.'*R(:,3), 0);
end
