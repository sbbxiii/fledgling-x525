function out = simulateX525Matlab(P, Pplant)
%SIMULATEX525MATLAB  Pure-MATLAB simulation of the full mission.
%   out = simulateX525Matlab()  runs the identical controller code used in
%   the Simulink/Simscape models against the Newton-Euler plant in
%   plant/quadRigidBody.m. No toolboxes needed; handy for gain tuning.
%   Controller runs at P.Ts, plant is integrated with RK4 at P.Ts/8.
%   out = simulateX525Matlab(P, Pplant) flies the controller designed with
%   P on a different (e.g. perturbed) plant Pplant - used for robustness.
if nargin < 1, P = x525Params(); end
if nargin < 2, Pplant = P; end
Pc = x525NumericParams(P);
Pp = x525NumericParams(Pplant);
Ts = P.Ts;  nSub = 8;  h = Ts/nSub;
N  = round(P.mission.tEnd/Ts);

x = zeros(21,1);
x(3) = P.h0 - Pplant.m*P.g/(4*P.contact.k);         % resting on the skids
x(7) = 1;                                        % identity attitude
xi = zeros(3,1); zi = zeros(4,1);
tau = zeros(4,1);

out.t = (0:N)'*Ts;
[out.p, out.v, out.pRef, out.eul] = deal(zeros(N+1,3));
out.yawRef = zeros(N+1,1);
[out.Omega, out.OmegaCmd, out.tau, out.theta] = deal(zeros(N+1,4));
out.R = zeros(3,3,N+1);

for k = 0:N
    t = k*Ts;
    p = x(1:3) - [0;0;P.h0]; v = x(4:6);
    R = quatToRotm(x(7:10)/norm(x(7:10))); w = x(11:13); Om = x(14:17);

    [pRef, vRef, aRef, yawRef, arm, intEn] = missionReference(t, Pc);
    [T, b3d, xi] = positionControl(pRef, vRef, aRef, p, v, R, xi, intEn, Pc);
    M = attitudeControlSO3(b3d, yawRef, R, w, Pc);
    OmCmd = controlAllocation(T, M, arm, Pc);
    [tau, zi] = rotorSpeedLoop(OmCmd, Om, zi, Pc);

    i = k + 1;
    out.p(i,:) = p.'; out.v(i,:) = v.'; out.pRef(i,:) = pRef.';
    out.yawRef(i,1) = yawRef;
    out.R(:,:,i) = R; out.eul(i,:) = rotmToEulZYX(R);
    out.Omega(i,:) = Om.'; out.OmegaCmd(i,:) = OmCmd.'; out.tau(i,:) = tau.';
    out.theta(i,:) = x(18:21).';

    if k == N, break, end
    for s = 1:nSub
        k1 = quadRigidBody(x,          tau, Pp);
        k2 = quadRigidBody(x + h/2*k1, tau, Pp);
        k3 = quadRigidBody(x + h/2*k2, tau, Pp);
        k4 = quadRigidBody(x + h*k3,   tau, Pp);
        x  = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
    end
end
out.source = 'MATLAB reference (RK4)';
end
