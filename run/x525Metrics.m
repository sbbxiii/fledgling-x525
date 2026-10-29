function m = x525Metrics(out, P)
%X525METRICS  Mission performance figures (same definitions as the product page).
%   out: struct with fields t, p, pRef, eul, Omega (from any of the simulators)
if nargin < 2, P = x525Params(); end
t = out.t;
fly = t >= P.mission.wp(2,1) & t <= P.mission.wp(end-1,1);      % takeoff .. touchdown
air = t >= P.mission.wp(3,1) & t <= P.mission.wp(end-2,1);      % at altitude
lat = t >= P.mission.wp(4,1) & t <= P.mission.wp(end-3,1);      % in-flight maneuvers
e = out.p - out.pRef;
m.rmsPos      = sqrt(mean(sum(e(fly,:).^2, 2)));
m.maxAltErr   = max(abs(e(air,3)));
m.landOffset  = norm(out.p(end,1:2));
m.finalAlt    = out.p(end,3);
m.maxRollLat  = rad2deg(max(abs(out.eul(lat,1))));
m.maxYaw      = rad2deg(max(abs(out.eul(fly,3))));
m.maxPitch    = rad2deg(max(abs(out.eul(fly,2))));
m.maxTilt     = rad2deg(max(acos(min(cos(out.eul(fly,1)).*cos(out.eul(fly,2)),1))));
m.OmegaHover  = mean(mean(abs(out.Omega(t>2.6 & t<2.95,:))));
m.OmegaMax    = max(abs(out.Omega(:)));
end
