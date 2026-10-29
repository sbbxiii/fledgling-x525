function [pRef, vRef, aRef, yawRef, armScale, intEnable] = missionReference(t, Pc)
%MISSIONREFERENCE  Smooth reference from the mission waypoint table.
%   Rest-to-rest quintic (minimum-jerk) segments between waypoints give
%   position, velocity and acceleration references (C2 continuous); the
%   acceleration is used as feed-forward by the position controller.
%   armScale ramps the rotors up during spin-up and down after landing.
wp = Pc.mission.wp;
n  = size(wp, 1);
pRef = wp(n, 2:4).';  vRef = zeros(3,1);  aRef = zeros(3,1);
yawRef = deg2rad(wp(n, 5));
if t < wp(1,1)
    pRef = wp(1, 2:4).';
    yawRef = deg2rad(wp(1, 5));
end
for k = 1:n-1
    t0 = wp(k,1); t1 = wp(k+1,1);
    if t >= t0 && t < t1
        T = t1 - t0;
        [s, sd, sdd] = quintic((t - t0)/T);
        d = (wp(k+1, 2:4) - wp(k, 2:4)).';
        pRef = wp(k, 2:4).' + d*s;
        vRef = d*sd/T;
        aRef = d*sdd/T^2;
        yawRef = deg2rad(wp(k,5) + (wp(k+1,5) - wp(k,5))*s);
        break
    end
end

% Motor arming: smooth ramp up during spin-up, ramp down to motors-off after landing
m = Pc.mission;
if t < m.tSpinUp
    armScale = quintic(t/m.tSpinUp);
elseif t < m.tLanded
    armScale = 1;
elseif t < m.tCut
    armScale = 1 - quintic((t - m.tLanded)/(m.tCut - m.tLanded));
else
    armScale = 0;
end
% Integrators only run while flying the mission
intEnable = double(t >= m.tSpinUp && t < m.tLanded - 0.1);
end

function [s, sd, sdd] = quintic(x)
x = min(max(x, 0), 1);
s   = 10*x^3 - 15*x^4 + 6*x^5;
sd  = 30*x^2 - 60*x^3 + 30*x^4;
sdd = 60*x - 180*x^2 + 120*x^3;
end
