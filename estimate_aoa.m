function [est_angle] = estimate_aoa(rx1, rx2, fs)
% ESTIMATE_AOA  Phase-difference angle-of-arrival estimator.
%
%   est_angle = estimate_aoa(rx1, rx2, fs)
%
%   rx1, rx2  : N×1 complex IQ streams from antenna 1 and 2
%   fs        : sample rate in Hz
%   est_angle : estimated jammer AoA in degrees

f0      = 1575.42e6;
c       = 3e8;
lambda  = c / f0;
d       = lambda / 2;

N       = length(rx1);
freqs   = (-N/2 : N/2-1) * (fs/N);

X1      = fftshift(fft(rx1));
X2      = fftshift(fft(rx2));

[~, idx] = max(abs(X1));

phase_diff = angle(X2(idx) * conj(X1(idx)));

sin_val    = phase_diff * lambda / (2 * pi * d);
sin_val    = max(-1, min(1, sin_val));
est_angle  = asind(sin_val);

end