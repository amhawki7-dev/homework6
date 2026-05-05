clc; clear; close all

A = [-2 -0.02; 1 -10];
B = [2; 0];
C = [0 1];

Q = diag([10 50]);
R = 1;

K = lqr(A,B,Q,R);

tspan = [0 10];
x0 = [0;0];

% reference
r = @(t) sin(2*t);
rdot = @(t) 2*cos(2*t);
rddot = @(t) -4*sin(2*t);

% dynamics
f = @(t,x) A*x + B*( ...
    (8.01*sin(2*t) + 12*cos(2*t)) ... % u_ff
    - K*( x - [rdot(t)+10*r(t); r(t)] ) ...
);

[t,x] = ode45(f,tspan,x0);

y = x(:,2);
rvals = sin(2*t);
e = rvals - y;

% control input
u = zeros(length(t),1);
for i = 1:length(t)
    xr = [2*cos(2*t(i)) + 10*sin(2*t(i)); sin(2*t(i))];
    uff = 8.01*sin(2*t(i)) + 12*cos(2*t(i));
    u(i) = uff - K*(x(i,:)' - xr);
end

% plots 

figure
subplot(3,1,1)
plot(t,y,'b',t,rvals,'r--','LineWidth',1.5)
title('Output vs Reference')
legend('y(t)','r(t)')

subplot(3,1,2)
plot(t,e,'k','LineWidth',1.5)
title('Tracking Error')

subplot(3,1,3)
plot(t,u,'LineWidth',1.5)
title('Control Input')