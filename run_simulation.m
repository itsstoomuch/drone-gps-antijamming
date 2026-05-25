% RUN_SIMULATION  Master script — calls all four functions and plots results.

clear; clc; close all;

%% ── 1. Generate scene ────────────────────────────────────────────────────
N = 4096;
[rx1, rx2, fs, true_angle] = generate_iq_scene(N);

%% ── 2. Detect jammer ─────────────────────────────────────────────────────
[detected, power_db] = detect_jammer(rx1, fs);

%% ── 3. Estimate AoA ──────────────────────────────────────────────────────
est_angle = estimate_aoa(rx1, rx2, fs);
aoa_error = abs(est_angle - true_angle);

%% ── 4. Null steering ─────────────────────────────────────────────────────
[output, w1, w2] = null_steering(rx1, rx2, est_angle);

f0     = 1575.42e6;
c      = 3e8;
lambda = c / f0;
d      = lambda / 2;
t      = (0:N-1).'/fs;
A_jam  = 10^(30/20);
psi_j  = 2*pi*d*sind(true_angle)/lambda;
jam1   = A_jam * ones(N,1);
jam2   = A_jam * exp(1j*psi_j) * ones(N,1);
jam_before  = mean(abs(jam1).^2);
jam_after   = mean(abs(w1*jam1 + w2*jam2).^2);
suppression = 10*log10(jam_before / jam_after);

%% ── 5. Console summary ───────────────────────────────────────────────────
fprintf('\n======= DRONE GPS ANTI-JAMMING SIMULATION =======\n');
fprintf('  True jammer angle     : %.1f deg\n', true_angle);
fprintf('  Estimated angle       : %.1f deg\n', est_angle);
fprintf('  AoA error             : %.2f deg\n', aoa_error);
fprintf('  Jammer suppression    : %.1f dB\n',  suppression);
fprintf('  Jammer detected       : %s\n', string(detected));
fprintf('=================================================\n\n');

%% ── 6. Plots ─────────────────────────────────────────────────────────────
figure('Name','Drone GPS Anti-Jamming','Position',[100 100 1200 800]);

% ── Subplot 1: FFT spectrum ───────────────────────────────────────────────
subplot(2,2,1);
freqs  = (-N/2 : N/2-1) * (fs/N);
X1     = fftshift(fft(rx1));
psd_db = 10*log10(abs(X1).^2/N + 1e-12);
plot(freqs/1e6, psd_db, 'b', 'LineWidth', 1.2);
xlabel('Frequency offset (MHz)');
ylabel('Power (dB)');
title('FFT Spectrum — Before Null Steering');
grid on;
xline(0, 'r--', 'GPS L1 / Jammer', 'LineWidth', 1.5);
xlim([-5 5]);
ylim([-30 80]);

% ── Subplot 2: Polar antenna pattern ─────────────────────────────────────
subplot(2,2,2);
angles_deg = -90 : 0.5 : 90;
pattern    = zeros(1, length(angles_deg));
for k = 1:length(angles_deg)
    psi_k      = 2*pi*d*sind(angles_deg(k))/lambda;
    a_k        = [1; exp(1j*psi_k)];
    w_vec      = [w1; w2];
    pattern(k) = abs(w_vec.' * a_k);
end
pattern_db = 20*log10(pattern + 1e-6);
pattern_db = pattern_db - max(pattern_db);
pattern_db = max(pattern_db, -40);
r_pattern  = pattern_db + 40;

% Standard convention: 0° = top, +angle = right
% x = r * sin(angle),  y = r * cos(angle)
x_pat = r_pattern .* sind(angles_deg);
y_pat = r_pattern .* cosd(angles_deg);

cla; hold on;

% Reference circles
for r = [10 20 30 40]
    th = linspace(-pi/2, pi/2, 200);
    plot(r*sin(th), r*cos(th), 'Color', [0.4 0.4 0.4], 'LineWidth', 0.5);
end

% Reference angle spokes and labels
for ang = -90:30:90
    plot([0 45*sind(ang)], [0 45*cosd(ang)], ...
        'Color', [0.4 0.4 0.4], 'LineWidth', 0.5);
    text(49*sind(ang), 49*cosd(ang), sprintf('%d°', ang), ...
        'HorizontalAlignment', 'center', 'FontSize', 9, 'Color', 'w');
end

% Beam pattern
plot(x_pat, y_pat, 'b', 'LineWidth', 2, 'DisplayName', 'Pattern');

% Jammer direction line at +30° (right side)
r_line = [0 42];
plot(r_line.*sind(30), r_line.*cosd(30), 'r--', 'LineWidth', 2, ...
    'DisplayName', 'Jammer 30°');

% GPS direction line at +60° (right side)
plot(r_line.*sind(60), r_line.*cosd(60), 'g--', 'LineWidth', 2, ...
    'DisplayName', 'GPS 60°');

axis equal; axis off;
xlim([-55 55]); ylim([-5 55]);
title('Array Pattern (dB) — Null at 30°, GPS at 60°');
legend('Pattern','Jammer 30°','GPS 60°', ...
    'Location','southeast','TextColor','w', ...
    'Color','none','EdgeColor','none');
% ── Subplot 3: IQ time domain ─────────────────────────────────────────────
subplot(2,2,3);
t_us   = t(1:200) * 1e6;
before = real(rx1(1:200));
after  = real(output(1:200));
plot(t_us, before, 'r', 'LineWidth', 1.0, 'DisplayName', 'Before (rx1)');
hold on;
plot(t_us, after,  'b', 'LineWidth', 1.0, 'DisplayName', 'After null steering');
xlabel('Time (\mus)');
ylabel('Amplitude');
title('IQ Time Domain — Before vs After');
legend('Location','northeast');
grid on;

% ── Subplot 4: Summary text panel ────────────────────────────────────────
subplot(2,2,4);
axis off;
summary = {
    'SIMULATION SUMMARY'
    '─────────────────────────────'
    sprintf('True jammer angle  :  %.1f°',  true_angle)
    sprintf('Estimated angle    :  %.1f°',  est_angle)
    sprintf('AoA error          :  %.2f°',  aoa_error)
    sprintf('Jammer suppression :  %.1f dB', suppression)
    sprintf('Jammer detected    :  %s',      string(detected))
    '─────────────────────────────'
    'Target: suppression > 15 dB'
    'Target: AoA error   < 10 deg'
};
for i = 1:length(summary)
    text(0.05, 1 - i*0.09, summary{i}, ...
        'FontSize', 11, 'FontName', 'Courier', ...
        'Units', 'normalized', 'Interpreter', 'none');
end