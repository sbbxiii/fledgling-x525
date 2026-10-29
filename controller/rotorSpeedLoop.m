function [tau, zi] = rotorSpeedLoop(OmegaCmd, Omega, zi, Pc)
%ROTORSPEEDLOOP  Per-motor speed controller (ESC) -> shaft torque.
%   tau = J_r w_b (Omega_cmd - Omega) + k_M Omega_cmd|Omega_cmd| + K_i int(e)
%   The aerodynamic drag torque is fed forward. The shaft torque reacts on
%   the airframe, which is what yaws the vehicle.
mo = Pc.motor;
Jr = Pc.rotor.I(3);
e  = OmegaCmd - Omega;
zi = zi + e*Pc.Ts;
zi = min(max(zi, -mo.tauMax/mo.Ki), mo.tauMax/mo.Ki);
tau = Jr*mo.wb*e + Pc.aero.kM*OmegaCmd.*abs(OmegaCmd) + mo.Ki*zi;
tau = min(max(tau, -mo.tauMax), mo.tauMax);
end
