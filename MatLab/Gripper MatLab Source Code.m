% EMT 2433 - Step 1: System Targets, Mobility & Linkage Synthesis
clear; clc; close all;

%% 1. MASTER DIMENSIONAL PARAMETERS (Match in Inventor fx)
L1 = 42;        % Link 1: Ground distance O1 to O2 (mm)
L2 = 16;        % Link 2: Input crank O1 to Pin A (mm)
L3 = 44;        % Link 3: Coupler Pin A to Pin B (mm)
L4 = 32;        % Link 4: Upper finger rocker arm O2 to Pin B (mm)
L_jaw = 85;     % Link 4 & 8: Jaw length from O2 / O3 to fingertip (mm)
r_pin = 22;     % Link 4 & 8: Slider-crank pin offset from O2 / O3 (mm)
L5 = 45;        % Link 5: Connecting rod 1 (Pin C1 to slider) (mm)
L7 = 45;        % Link 7: Connecting rod 2 (Slider to Pin C2) (mm)
y_O2 = 25;      % O2 vertical distance above slider centerline (mm)
y_O3 = -25;     % O3 vertical distance below slider centerline (mm)

% Fixed rigid-body angles on Finger 1 (Link 4) relative to O2->B arm
alpha_jaw = deg2rad(-145); % Angles jaw tip downward toward centerline
alpha_C1  = deg2rad(-115); % Angles transmission pin C1 toward slider

%% 2. MOBILITY (GRUBLER) & GRASHOF VERIFICATION
n = 8;          % 1 Ground + 7 moving rigid links
j1 = 10;        % 9 revolute pin joints (ternary slider pin = 2) + 1 slider
M = 3*(n - 1) - 2*j1;

links = sort([L1, L2, L3, L4]);
S_plus_L = links(1) + links(4);
P_plus_Q = links(2) + links(3);

fprintf('--- MOBILITY & GRASHOF CHECK ---\n');
fprintf('Degrees of Freedom M = %d DOF (Target: 1 DOF)\n', M);
fprintf('Grashof Check: S + L = %.1f mm < P + Q = %.1f mm (Valid Crank-Rocker)\n\n', S_plus_L, P_plus_Q);

%% 3. KINEMATIC POSITION SWEEP (Capped at 60 deg before reversal)
theta2_deg = linspace(15, 60, 91); % Safe monotonic closing range
theta2 = deg2rad(theta2_deg);

theta4_deg = zeros(size(theta2));
mu_deg     = zeros(size(theta2));
x_slider   = zeros(size(theta2));
jaw_gap    = zeros(size(theta2));

O1 = [0, 0];
O2 = [L1, y_O2];
O3 = [L1, y_O3];

for k = 1:numel(theta2)
    % Pin A position on rotating crank
    A = O1 + L2 * [cos(theta2(k)), sin(theta2(k))];
    
    % Circle-circle intersection for Pin B (Coupler L3 & Rocker L4)
    d = norm(O2 - A);
    a = (L3^2 - L4^2 + d^2) / (2 * d);
    h = sqrt(L3^2 - a^2);
    P_mid = A + a * (O2 - A) / d;
    perp = [-(O2(2)-A(2)), O2(1)-A(1)] / d;
    B = P_mid + h * perp;
    
    % Rocker angle theta4
    ang_B = atan2(B(2) - O2(2), B(1) - O2(1));
    theta4_deg(k) = rad2deg(ang_B);
    
    % Transmission angle mu at Pin B
    v_BA = (A - B) / norm(A - B);
    v_BO2 = (O2 - B) / norm(O2 - B);
    mu_deg(k) = rad2deg(acos(dot(v_BA, v_BO2)));
    
    % Finger 1 jaw tip & Pin C1 (rigidly attached to Link 4)
    ang_jaw1 = ang_B + alpha_jaw;
    ang_C1   = ang_B + alpha_C1;
    tip1 = O2 + L_jaw * [cos(ang_jaw1), sin(ang_jaw1)];
    C1   = O2 + r_pin * [cos(ang_C1),   sin(ang_C1)];
    
    % Linear slider position on y = 0 driven by Connecting Rod L5
    dx = sqrt(L5^2 - C1(2)^2);
    x_slider(k) = C1(1) - dx;
    
    % Symmetric Finger 2 jaw tip mirrored across y = 0
    tip2 = [tip1(1), -tip1(2)];
    jaw_gap(k) = tip1(2) - tip2(2);
end

fprintf('--- STROKE SUMMARY (theta2: 15 deg -> 60 deg) ---\n');
fprintf('Jaw Opening: %.1f mm (Open) -> %.1f mm (Closed)\n', jaw_gap(1), jaw_gap(end));
fprintf('Slider Travel: %.1f mm -> %.1f mm (Total stroke = %.1f mm)\n', x_slider(1), x_slider(end), abs(x_slider(end)-x_slider(1)));
fprintf('Transmission Angle Range: %.1f deg to %.1f deg (Safe: 40-140 deg)\n', min(mu_deg), max(mu_deg));

%% 4. GENERATE REPORT FIGURES
figure('Name', 'Step 1A: Four-Bar Kinematics', 'Position', [100, 100, 950, 380]);
subplot(1,2,1);
plot(theta2_deg, theta4_deg, 'LineWidth', 2.2); grid on;
xlabel('Input Crank Angle \theta_2 (deg)'); ylabel('Rocker Angle \theta_4 (deg)');
title('Four-Bar Output Rocker Angle');

subplot(1,2,2);
plot(theta2_deg, mu_deg, 'LineWidth', 2.2); hold on;
yline(40, '--r', 'Min Limit (40^\circ)'); yline(140, '--r', 'Max Limit (140^\circ)');
ylim([30 150]); grid on;
xlabel('Input Crank Angle \theta_2 (deg)'); ylabel('Transmission Angle \mu (deg)');
title('Transmission Angle Quality');

figure('Name', 'Step 1B: Gripper Jaw & Slider Output', 'Position', [120, 140, 950, 380]);
subplot(1,2,1);
plot(theta2_deg, jaw_gap, 'LineWidth', 2.2); grid on;
xlabel('Input Crank Angle \theta_2 (deg)'); ylabel('Jaw Tip Opening (mm)');
title('Dual-Finger Jaw Closing Curve');

subplot(1,2,2);
plot(theta2_deg, x_slider, 'LineWidth', 2.2); grid on;
xlabel('Input Crank Angle \theta_2 (deg)'); ylabel('Slider X Position (mm)');
title('Central Slider Linear Displacement');
