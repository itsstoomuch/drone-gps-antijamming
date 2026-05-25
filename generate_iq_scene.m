function [rx1, rx2, fs, true_angle] = generate_iq_scene(N)

f0      = 1575.42e6;
c       = 3e8;
lambda  = c / f0;
d       = lambda / 2;

fs      = 10e6;
t       = (0:N-1).' / fs;

theta_gps  = 60;
theta_jam  = 30;
true_angle = theta_jam;

psi_gps = 2*pi * d * sind(theta_gps) / lambda;
psi_jam = 2*pi * d * sind(theta_jam) / lambda;

% GPS: weak baseband tone at +0.1 MHz (just visible above noise)
A_gps   = 1.0;
f_gps   = 0.1e6;
gps_sig = A_gps * exp(1j * 2*pi * f_gps .* t);

% Jammer: strong tone at 0 Hz — sits exactly on GPS L1 red line
A_jam   = 10^(30/20);
jam_sig = A_jam * ones(N, 1);

noise_power = 0.1;
noise1 = noise_power * (randn(N,1) + 1j*randn(N,1)) / sqrt(2);
noise2 = noise_power * (randn(N,1) + 1j*randn(N,1)) / sqrt(2);

rx1 = gps_sig + jam_sig + noise1;
rx2 = gps_sig .* exp(1j*psi_gps) + jam_sig .* exp(1j*psi_jam) + noise2;

end