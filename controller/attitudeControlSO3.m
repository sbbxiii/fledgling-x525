function [M, eR] = attitudeControlSO3(b3d, yawRef, R, w, Pc)
%ATTITUDECONTROLSO3  Geometric attitude controller on SO(3).
%   Builds Rd from the desired thrust direction b3d and the heading yawRef:
%     b2d = b3d x b1c / |.|,  b1d = b2d x b3d,  Rd = [b1d b2d b3d]
%   then
%     e_R = 1/2 vee(Rd'R - R'Rd),   e_w = w   (w_d ~ 0 on the smooth path)
%     M   = -K_R e_R - K_W e_w + w x J w
%   Lee, Leok & McClamroch, "Geometric tracking control of a quadrotor UAV
%   on SE(3)", CDC 2010. No Euler-angle singularities.
b1c = [cos(yawRef); sin(yawRef); 0];
b2d = cross(b3d, b1c);
nb  = norm(b2d);
if nb < 1e-6
    b2d = [0; 1; 0];
else
    b2d = b2d/nb;
end
b1d = cross(b2d, b3d);
Rd  = [b1d b2d b3d];

E  = Rd.'*R - R.'*Rd;
eR = 0.5*[E(3,2); E(1,3); E(2,1)];
M  = -Pc.ctrl.KR*eR - Pc.ctrl.KW*w + cross(w, Pc.J*w);
end
