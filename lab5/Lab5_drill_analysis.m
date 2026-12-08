clc;
clear;
format short e;
% Lab 5 drill: highest-speed gear, no external load (user's intended case).
% Photo-derived gearing and assumed parameters; motor no-load calibration only.

%% Known speeds and photo-derived planetary gearing
motor_rpm0 = 12800; chuck_rpm0 = 1300; % User-reported no-load readings.
omega_m0 = motor_rpm0*2*pi/60;
Nemp = motor_rpm0/chuck_rpm0;          % Measured quotient, for comparison only.
N = (1+42/12)*(1+35/15);              % Adopted photo-derived ratio; middle bypassed.
ratio_error_pct = 100*abs(Nemp-N)/N;
chuck_rpm_predicted = motor_rpm0/N;
% The modeled two-stage path is an assumption, not a fit to the chuck reading.

%% Geometry, inertia and output-shaft compliance
Jm = 5e-6; % kg m^2; assumed 80 g, 11 mm-radius rotor: 4.84e-6, rounded.
Jc = 3e-5; % kg m^2; assumed solid 150 g, 20 mm-radius chuck.
d = 6e-3; ell = 25e-3; G = 79e9;      % Assumed shaft: m, m, Pa.
Jpolar = pi*d^4/32; ks = G*Jpolar/ell; Cs = 1/ks;
% Geometry/material are unmeasured; Cs is not the axial clutch spring.

%% DC motor and no-load loss calibration
U0 = 20;                              % V; assumed effective voltage from label.
Re = 0.2; L = 0.2e-3; I0 = 1;        % Assumed ohm, H and no-load A.
lambda = 0.9;                         % Assumed split of input-reflected loss.
K = (U0-Re*I0)/omega_m0;
Beq = K*I0/omega_m0;
bm = lambda*Beq; bc = N^2*(1-lambda)*Beq;
tauL = 0;                             % No external load; internal losses remain.

%% States and equations: x = [pe; pm; pc; q], q = theta_m/N - theta_c
% pe=L*i; pm=Jm*omega_m; pc=Jc*omega_c; shaft torque=q/Cs.
A = [-Re/L, -K/Jm, 0, 0; K/L, -bm/Jm, 0, -1/(N*Cs); ...
     0, 0, -bc/Jc, 1/Cs; 0, 1/(N*Jm), -1/Jc, 0];
B = [1,0; 0,0; 0,-1; 0,0];           % Inputs [voltage; opposing chuck torque].
xdot = @(x,u,loadTorque) [u-Re*x(1)/L-K*x(2)/Jm; ...
    K*x(1)/L-bm*x(2)/Jm-x(4)/(N*Cs); ...
    x(4)/Cs-bc*x(3)/Jc-loadTorque; x(2)/(N*Jm)-x(3)/Jc];

%% Initial conditions: proposed voltage step from rest
x0 = zeros(4,1); input = [U0;tauL];
% Zero current, speeds and pretwist are startup assumptions, not observations.
D = diag(1./sqrt([L,Jm,Jc,Cs]));       % y=D*x gives stored energy H=y'*y/2.
Ae = D*A/D; Be = D*B; y0 = D*x0;

%% Steady state and energy checks
poles = eig(Ae); yss = -(Ae\(Be*input)); xss = D\yss;
steady_motor_rpm = xss(2)/Jm*60/(2*pi);
steady_chuck_rpm = xss(3)/Jc*60/(2*pi);
loss = diag([Re/L,bm/Jm,bc/Jc,0]);
energy_error = norm(Ae+Ae.'+2*loss,'fro')/max(1,norm(Ae,'fro'));
steady_error = norm(Ae*yss+Be*input,inf)/max(1,norm(Be*input,inf));
fit_error = max(abs([steady_motor_rpm/motor_rpm0-1, ...
    steady_chuck_rpm/chuck_rpm_predicted-1, xss(1)/(L*I0)-1]));
probe = [L;Jm;Jc;Cs];
linear_error = norm(xdot(probe,U0,tauL)-A*probe-B*input,inf);
assert(energy_error<1e-11 && linear_error<1e-10,'Energy or equation check failed.');
assert(max(real(poles))<0 && steady_error<1e-9 && fit_error<1e-8, ...
    'Stability, motor calibration or gear-prediction check failed.');
% dH/dt = U0*i - Re*i^2 - bm*omega_m^2 - bc*omega_c^2 - tauL*omega_c.
envelope_time = -1/max(real(poles)); modal_Hz = max(abs(imag(poles)))/(2*pi);

%% Numerical response: base MATLAB only
Tend = max(0.05,10*envelope_time); maxStep = Tend/300;
if modal_Hz>0, maxStep = min(maxStep,1/(20*modal_Hz)); end
options = odeset('RelTol',1e-8,'AbsTol',1e-10,'Jacobian',Ae,'MaxStep',maxStep);
[t,y] = ode15s(@(t,y) Ae*y+Be*input,[0,Tend],y0,options);
x = (D\y.').';
i = x(:,1)/L; omega_m = x(:,2)/Jm; omega_c = x(:,3)/Jc; q = x(:,4);
H = sum(y.^2,2)/2;
exact_error = 0;
for k = unique(round(linspace(1,numel(t),25)))
    y_exact = yss+expm(Ae*t(k))*(y0-yss);
    exact_error = max(exact_error,norm(y(k,:).'-y_exact,inf));
end
exact_error = exact_error/max(1,norm(yss,inf));
assert(norm(x(1,:)-x0.',inf)<1e-12 && exact_error<5e-6 && ...
    all(isfinite(x(:))),'Initial state or ode15s/expm comparison failed.');

%% Parameter table and reusable results
symbol = {'N';'U0';'Re';'L';'I0';'K';'Jm';'Jc';'ks';'Cs';'bm';'bc'};
value = [N;U0;Re;L;I0;K;Jm;Jc;ks;Cs;bm;bc];
unit = {'1';'V';'ohm';'H';'A';'N m/A';'kg m^2';'kg m^2'; ...
    'N m/rad';'rad/(N m)';'N m s/rad';'N m s/rad'};
basis = {'Photo-derived; assumed path';'Assumed';'Assumed';'Assumed';'Assumed'; ...
    'Calibrated';'Assumed proxy';'Assumed proxy';'Assumed geometry'; ...
    'Assumed geometry';'Calibrated, assumed split';'Calibrated, assumed split'};
parameter_table = table(symbol,value,unit,basis);
parameters = struct('U0',U0,'Re',Re,'L',L,'I0',I0,'lambda',lambda, ...
    'N',N,'K',K,'Jm',Jm,'Jc',Jc,'bm',bm,'bc',bc,'Cs',Cs,'ks',ks, ...
    'shaft_d',d,'shaft_length',ell,'shaft_G',G,'load_torque',tauL);
checks = struct('energy_error',energy_error,'steady_error',steady_error, ...
    'motor_and_prediction_error',fit_error,'linear_error',linear_error,'expm_error',exact_error);
results = struct('parameters',parameters,'parameter_table',parameter_table, ...
    'A',A,'B',B,'x0',x0,'steady_state',xss,'poles',poles,'checks',checks, ...
    'Nemp',Nemp,'ratio_error_pct',ratio_error_pct, ...
    'reported_rpm',[motor_rpm0,chuck_rpm0],'predicted_chuck_rpm',chuck_rpm_predicted, ...
    'time_s',t,'state',x,'current_A',i,'motor_rpm',omega_m*60/(2*pi), ...
    'chuck_rpm',omega_c*60/(2*pi),'energy_J',H, ...
    'envelope_time_s',envelope_time,'modal_Hz',modal_Hz);

%% Display results
fprintf('LAB 5: highest-speed gear, no external load (intended condition)\n');
fprintf('Modeled photo ratio N = %.3f; measured Nemp = %.6f; discrepancy = %.2f%%\n', ...
    N,Nemp,ratio_error_pct);
fprintf('Photo-derived model predicts %.3f rpm; reported chuck speed is 1300 rpm.\n',chuck_rpm_predicted);
disp(parameter_table);
disp('A matrix for [pe; pm; pc; q]:'); disp(A);
disp('Poles (1/s):'); disp(poles);
fprintf('Steady motor/chuck: %.3f / %.3f rpm; current %.3f A\n', ...
    steady_motor_rpm,steady_chuck_rpm,xss(1)/L);
fprintf('Modal envelope time %.4f s; oscillatory frequency %.2f Hz\n',envelope_time,modal_Hz);
fprintf('Energy residual %.3e; ode15s/expm error %.3e\n',energy_error,exact_error);
fprintf('Motor no-load calibration only; the chuck-speed discrepancy remains.\n');

%% Four-panel response plot
figure('Color','w','Position',[100,100,1000,680]);
subplot(2,2,1);
plot(t,omega_m*60/(2*pi),t,N*omega_c*60/(2*pi),'--','LineWidth',1.2); grid on;
xlabel('Time (s)'); ylabel('Motor-referred speed (rpm)');
legend('Motor','15 x chuck','Location','best'); title('Photo-derived N = 15, no external load');
subplot(2,2,2); plot(t,i,'LineWidth',1.2); grid on;
xlabel('Time (s)'); ylabel('Current (A)'); title('Predicted current; not measured');
subplot(2,2,3); plot(t,1000*q,'LineWidth',1.2); grid on;
xlabel('Time (s)'); ylabel('Shaft twist (mrad)'); title('Assumed shaft geometry');
subplot(2,2,4); plot(t,H,'LineWidth',1.2); grid on;
xlabel('Time (s)'); ylabel('Stored energy (J)'); title('Assumed-parameter prediction');
