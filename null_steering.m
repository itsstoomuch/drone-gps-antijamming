function [output, w1, w2] = null_steering(rx1, rx2, est_angle)

f0      = 1575.42e6;
c       = 3e8;
lambda  = c / f0;
d       = lambda / 2;

% Phase shift jammer introduces at antenna 2 vs antenna 1
psi     = 2 * pi * d * sind(est_angle) / lambda;

% For perfect cancellation: w1 + w2*exp(j*psi) = 0
% Therefore: w2 = -w1 * exp(-j*psi)
% Set w1 = exp(j*psi), w2 = -1 gives same null
% Set w1 = 1, w2 = -exp(-j*psi) for correct cancellation
w1      =  1;
w2      = -exp(-1j * psi);

% Normalise
norm_factor = sqrt(abs(w1)^2 + abs(w2)^2);
w1      = w1 / norm_factor;
w2      = w2 / norm_factor;

output  = w1 * rx1 + w2 * rx2;

end