%% MATLAB Project: PID Control of a Chemical Process
% Author: Suhani Kesherwani
% Description: 
%   Simulation of a first-order chemical process using both
%   analytical (transfer function) and numerical (ODE45) approaches.
%   Compares the performance of P, PI, and PID controllers with plots
%   and performance metrics.

clc; clear; close all;

%% Process Parameters (First-order process model)
K = 2;       % Process gain
tau = 5;     % Time constant (s)
Gp = tf(K, [tau 1]);  % Transfer function of process

%% Controllers
Kp = 1; Ki = 0.5; Kd = 0.1;  % PID gains (can be tuned)

Gc_P   = pid(Kp,0,0);       % P Controller
Gc_PI  = pid(Kp,Ki,0);      % PI Controller
Gc_PID = pid(Kp,Ki,Kd);     % PID Controller

%% Closed-loop systems (Analytical: Transfer function method)
sys_P   = feedback(Gc_P*Gp,1);
sys_PI  = feedback(Gc_PI*Gp,1);
sys_PID = feedback(Gc_PID*Gp,1);

%% Step Responses (Analytical)
t = 0:0.1:50;
figure;
step(sys_P, t); hold on;
step(sys_PI, t);
step(sys_PID, t);
legend('P Controller','PI Controller','PID Controller');
title('Closed-Loop Step Response (Transfer Function Method)');
xlabel('Time (s)'); ylabel('Output');
grid on;
saveas(gcf,'step_response.png');

%% Performance Metrics
info_P   = stepinfo(sys_P);
info_PI  = stepinfo(sys_PI);
info_PID = stepinfo(sys_PID);

disp('--- Performance Metrics ---');
disp('P Controller:'), disp(info_P);
disp('PI Controller:'), disp(info_PI);
disp('PID Controller:'), disp(info_PID);

%% Numerical Simulation using ODE45 (P Controller Example)
r = 1; % setpoint
ode_P = @(t,y) (K*(Kp*(r-y)) - y)/tau;   % Process ODE with P control
[t_num,y_num] = ode45(ode_P, [0 50], 0);

figure;
plot(t_num,y_num,'r','LineWidth',1.5);
xlabel('Time (s)'); ylabel('Output');
title('Numerical Simulation of P Controller using ODE45');
grid on;
saveas(gcf,'ode45_response.png');

%% Helper functions for Integral and Derivative (for PI/PID ODEs)
function val = integral_error(~,y)
    persistent errSum
    if isempty(errSum), errSum = 0; end
    errSum = errSum + (1-y)*0.1; % simple approximation
    val = errSum;
end

function val = derivative_error(~,y)
    persistent prevError
    if isempty(prevError), prevError = 1-y; end
    val = ((1-y) - prevError)/0.1; % difference approximation
    prevError = 1-y;
end