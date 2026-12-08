clc; clear; close all;

A = [0, 0, 0];
B0 = [0, 3.81, 0];
C0 = [14.75, 0, 0];
L_AB = norm(B0 - A);
L_BC = norm(C0 - B0);
rpm = 20;
e = 0;
branch = 1;
cmToMm = 10;

theta = (0:359)';
th = deg2rad(theta);
omega2 = rpm * 2*pi/60;
t = theta / (6*rpm);

Bx = L_AB * cos(th);
By = L_AB * sin(th);
disc = L_BC^2 - (e - By).^2;
if any(disc < 0)
    error('No intersection. Check L_AB, L_BC, or e.');
end
Cx = Bx + branch * sqrt(disc);
th3 = atan2(e - By, Cx - Bx);

omega3 = -L_AB * omega2 * cos(th) ./ (L_BC * cos(th3));
vC = -L_AB * omega2 * sin(th) - L_BC * sin(th3) .* omega3;
alpha3 = (L_AB * omega2^2 * sin(th) + L_BC * sin(th3) .* omega3.^2) ...
    ./ (L_BC * cos(th3));
aC = -L_AB * omega2^2 * cos(th) ...
    - L_BC * (cos(th3) .* omega3.^2 + sin(th3) .* alpha3);

fprintf('L_AB = %.4f, L_BC = %.4f\n', L_AB, L_BC);
fprintf('Stroke = %.4f (2*L_AB = %.4f)\n', max(Cx)-min(Cx), 2*L_AB);
fprintf('Cycle time = %.4f s, peak |omega3| = %.4f rad/s\n', 60/rpm, max(abs(omega3)));

results = table(t, theta, Cx*cmToMm, rad2deg(th3), omega3, ...
    vC*cmToMm, alpha3, aC*cmToMm, 'VariableNames', ...
    {'Time_s', 'Theta2_deg', 'Cx_mm', 'Theta3_deg', ...
     'Omega3_rads', 'vC_mmps', 'Alpha3_radss', 'aC_mmpss'});
writetable(results, fullfile(fileparts(mfilename('fullpath')), 'CrankSliderTheoretical.csv'));

figure;
subplot(2,1,1);
plot(t, omega3, 'LineWidth', 1.2);
grid on;
xlabel('Time (s)'); ylabel('\omega_3 (rad/s)');
title('Connecting rod angular velocity');

subplot(2,1,2);
plot(t, Cx*cmToMm, 'LineWidth', 1.2);
grid on;
xlabel('Time (s)'); ylabel('C_x (mm)');
title('Slider position');
