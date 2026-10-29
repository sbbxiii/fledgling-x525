function OmegaCmd = controlAllocation(T, M, armScale, Pc)
%CONTROLALLOCATION  Map collective thrust and body moments to rotor speeds.
%   [T; Mx; My; Mz] = A f,   A = [1 1 1 1; y_i; -x_i; -s_i k_M/k_F]
%   f = A^-1 [T; M] clipped to [fMin, fMax],   Omega_i = s_i sqrt(f_i/k_F)
%   Yaw comes from the rotor drag/reaction torques (last row of A).
%   armScale (0..1) scales the speeds during spin-up / spin-down.
f = Pc.alloc.Ainv*[T; M];
f = min(max(f, Pc.alloc.fMin), Pc.alloc.fMax);
OmegaCmd = armScale * Pc.rotor.dir(:) .* sqrt(f/Pc.aero.kF);
end
