function [detected, power_db] = detect_jammer(rx1, fs)
% DETECT_JAMMER  FFT-based jammer detection on antenna-1 stream.
%
%   [detected, power_db] = detect_jammer(rx1, fs)
%
%   rx1       : N×1 complex IQ stream from antenna 1
%   fs        : sample rate in Hz
%   detected  : 1 = jammer found, 0 = clear
%   power_db  : jammer peak power above noise floor in dB

N       = length(rx1);
freqs   = (-N/2 : N/2-1) * (fs/N);
X       = fftshift(fft(rx1));
psd     = abs(X).^2 / N;
psd_db  = 10*log10(psd + 1e-12);

noise_floor = median(psd_db);
peak_power  = max(psd_db);
power_db    = peak_power - noise_floor;
detected    = power_db > 10;

end