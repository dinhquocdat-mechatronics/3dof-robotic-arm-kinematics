%DEMO_CTC_FIGURE8  Computed-torque control of the 3-DOF arm on a figure-8 path.
%
%   1. Figure-8 (Lissajous) path for the tool point, period 8 s.
%   2. Joint reference from closed-loop inverse kinematics (DLS iterations);
%      velocities and accelerations by finite differences.
%   3. CTC:  tau = M(q)(qdd_r + Kd*de + Kp*e) + C(q,dq)*dq + G(q)
%   4. Plant integrated with RK4, once with the nominal model and once with a
%      20 % heavier camera (mismatch unknown to the controller).
%
%   Run from this folder:  demo_ctc_figure8
%   Python twin: ../python/demo_ctc_figure8.py (produced the README figure)

clear; clc;
addpath(fullfile(fileparts(mfilename('fullpath')), 'lib'));

P  = arm_params();
DT = 1e-3;  T_END = 8.0;
KP = 100;   KD = 20;                         % critically damped error dynamics
CENTER = [0.24; 0; 0.20];  AY = 0.06;  AZ = 0.04;  W = 2*pi/T_END;
pdes = @(t) CENTER + [0; AY*sin(W*t); AZ*sin(2*W*t)];

% ---- 1-2. joint reference by DLS inverse kinematics ----
t  = (0:DT:T_END)';  n = numel(t);
qr = zeros(n,3);  q = [0; 0.9; -1.6];
for k = 1:n
    for it = 1:50
        e = pdes(t(k)) - fk3(q, P);
        if norm(e) < 1e-10, break; end
        J = jac3(q, P.L1, P.L2);
        q = q + J' * ((J*J' + 1e-6*eye(3)) \ e);
    end
    qr(k,:) = q';
end
dqr  = gradient_cols(qr, DT);
ddqr = gradient_cols(dqr, DT);

% ---- 3-4. closed loop, nominal and heavier camera ----
heavy = P.vec;  heavy(3) = 1.2*heavy(3);
plants = {P.vec, heavy};
labels = {'nominal model', 'camera +20 %'};
X = cell(1,2);
for c = 1:2
    pp = plants{c};
    x  = [qr(1,:)' + [0.02; -0.02; 0.02]; zeros(3,1)];
    Xc = zeros(n,6);  Xc(1,:) = x';
    for k = 1:n-1                              % RK4, reference held over a step
        f  = @(x) closed_loop(x, qr(k,:)', dqr(k,:)', ddqr(k,:)', P.vec, pp, KP, KD);
        k1 = f(x); k2 = f(x + DT/2*k1); k3 = f(x + DT/2*k2); k4 = f(x + DT*k3);
        x  = x + DT/6*(k1 + 2*k2 + 2*k3 + k4);
        Xc(k+1,:) = x';
    end
    X{c} = Xc;
    e    = qr - Xc(:,1:3);
    rmse = sqrt(mean(e(t >= 1,:).^2, 1));
    fprintf('%-14s joint RMSE (t >= 1 s) = [%.2e %.2e %.2e] rad\n', labels{c}, rmse);
end

% ---- plots ----
figure('Color', 'w', 'Position', [100 100 1100 360]);
Pd = cell2mat(arrayfun(@(tk) pdes(tk)', t, 'UniformOutput', false));
A  = zeros(n,3);
for k = 1:n, A(k,:) = fk3(X{1}(k,1:3)', P)'; end
subplot(1,3,1);
plot(1e3*Pd(:,2), 1e3*Pd(:,3), 'k--', 1e3*A(:,2), 1e3*A(:,3), 'LineWidth', 1.3);
axis equal; grid on; xlabel('y [mm]'); ylabel('z [mm]');
title('(a) tool path, y-z plane'); legend('desired', 'CTC, nominal');
for c = 1:2
    subplot(1,3,1+c);
    plot(t, 1e3*(qr - X{c}(:,1:3)), 'LineWidth', 1.2); grid on;
    xlabel('time [s]'); ylabel('mrad');
    title(sprintf('(%c) joint error, %s', 'a'+c, labels{c}));
    legend('e_1', 'e_2', 'e_3', 'Location', 'southeast');
end

% ---------------------------------------------------------------------------
function dx = closed_loop(x, qr, dqr, ddqr, par_ctrl, par_plant, KP, KD)
q = x(1:3);  dq = x(4:6);
e = qr - q;  de = dqr - dq;
tau = M_func(q, par_ctrl)*(ddqr + KD*de + KP*e) ...
    + C_func(q, dq, par_ctrl)*dq + G_func(q, par_ctrl);
ddq = M_func(q, par_plant) \ (tau - C_func(q, dq, par_plant)*dq - G_func(q, par_plant));
dx  = [dq; ddq];
end

function D = gradient_cols(Y, h)
% Central differences column by column (same as numpy.gradient).
D = zeros(size(Y));
D(2:end-1,:) = (Y(3:end,:) - Y(1:end-2,:)) / (2*h);
D(1,:)   = (Y(2,:) - Y(1,:)) / h;
D(end,:) = (Y(end,:) - Y(end-1,:)) / h;
end
