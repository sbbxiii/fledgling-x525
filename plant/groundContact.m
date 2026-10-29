function [Fb, Mb] = groundContact(p, v, R, w, Pc)
%GROUNDCONTACT  Ground reaction at the four skid ends (ground plane z = 0).
%   Penalty spring-damper normal force + regularised Coulomb friction.
%   p, v world position/velocity of the body origin, R body->world, w body rates.
%   Fb, Mb: resultant force and moment about the body origin, in BODY axes
%   (ready for an External Force and Torque block on the body frame).
c  = Pc.contact;
Fb = zeros(3,1);
Mb = zeros(3,1);
for i = 1:size(c.pts, 2)
    r   = c.pts(:, i);
    pc  = p + R*r;
    pen = -pc(3);
    if pen > 0
        vc = v + R*cross(w, r);
        Fn = max(c.k*pen - c.c*vc(3), 0);
        vt = [vc(1); vc(2); 0];
        Ft = -c.mu*Fn*vt/sqrt(vt.'*vt + c.vEps^2);
        Fi = R.'*([0; 0; Fn] + Ft);
        Fb = Fb + Fi;
        Mb = Mb + cross(r, Fi);
    end
end
end
