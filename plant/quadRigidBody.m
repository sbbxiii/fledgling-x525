function xd = quadRigidBody(x, tau, Pc)
%QUADRIGIDBODY  Newton-Euler dynamics of the X525 with spinning rotors.
%   Plant of the Simulink validation model (runs without Simscape).
%   State x (21): p(3) world, v(3) world, q(4) body->world quaternion [w x y z],
%                 w(3) body rates, Omega(4) rotor speeds, theta(4) rotor angles
%   tau(4): motor shaft torques (positive about +z_B)
%     m dv/dt         = R e3 sum(k_F Omega_i^2) - m g e3 + F_contact
%     J dw/dt         = sum(r_i x f_i e3) - sum(tau_i) e3 - w x (J w + h_r) + M_contact
%     J_r dOmega_i/dt = tau_i - k_M Omega_i|Omega_i| - b Omega_i
%   h_r = J_r sum(Omega_i) e3 is the rotor angular momentum (gyroscopic term).
p = x(1:3); v = x(4:6); q = x(7:10); w = x(11:13); Om = x(14:17);
q = q/norm(q);
R = quatToRotm(q);

f  = Pc.aero.kF*Om.^2;
Q  = Pc.aero.kM*Om.*abs(Om);
Jr = Pc.rotor.I(3);

[Fb, Mc] = groundContact(p, v, R, w, Pc);

vd = R*([0; 0; sum(f)] + Fb)/Pc.m - [0; 0; Pc.g];

rp  = Pc.rotor.pos;
Mth = [rp(2,:)*f; -rp(1,:)*f; 0];
hr  = [0; 0; Jr*sum(Om)];
M   = Mth - [0; 0; sum(tau)] + Mc - cross(w, Pc.J*w + hr);
wd  = Pc.Jinv*M;

Omd = (tau - Q - Pc.rotor.bearingDamping*Om)/Jr;

qd = 0.5*[ -q(2) -q(3) -q(4);
            q(1) -q(4)  q(3);
            q(4)  q(1) -q(2);
           -q(3)  q(2)  q(1) ]*w;
qd = qd + 10*(1 - x(7:10).'*x(7:10))*q;     % keep |q| = 1

xd = [v; vd; qd; wd; Omd; Om];
end
