% plot_rover_log.m
% Bare-bones plots of one rover telemetry CSV from rover_ctl.
% Expects the 12-field log (13 columns incl. LaptopTime):
%  1 LaptopTime  2 RoverOnTime(ms)  3 Link_Lost  4 Bumper  5 Vbat(mV)
%  6 vL(mm/s)    7 vR(mm/s)         8 X(mm)      9 Y(mm)   10 Heading(deg)
% 11 RTS state  12 rxOK            13 rxErr
% (If you add the fault field later, it becomes column 12 and rxOK/rxErr shift.)

clear; close all;

file = 'rover_log_YYYYMMDD_HHMMSS.csv';   % <-- change to your log file

d = readmatrix(file);                      % skips the header row

t    = (d(:,2) - d(1,2)) / 1000;           % rover time, s from start of log
link = d(:,3);
bump = d(:,4);
vbat = d(:,5) / 1000;                      % V
vL   = d(:,6);
vR   = d(:,7);
x    = d(:,8);
y    = d(:,9);
hdg  = d(:,10);
rts  = d(:,11);

% 1) Odometry path (home = 0,0 after SET_HOME)
figure;
plot(x, y); hold on;
plot(0, 0, 'go');
plot(x(end), y(end), 'rx');
axis equal; grid on;
xlabel('x (mm)'); ylabel('y (mm)');
title('Odometry path');
legend('path', 'home', 'end');

% 2) Heading
figure;
plot(t, hdg); grid on;
xlabel('time (s)'); ylabel('heading (deg)');
title('Heading');

% 3) RTS state, link and bump
figure;
stairs(t, rts); hold on;
stairs(t, link);
stairs(t, bump);
grid on;
xlabel('time (s)'); ylabel('state / flag');
title('RTS state (0 off, 1 rotate, 2 drive, 3 arrived), link lost, bump');
legend('RTS', 'link lost', 'bump');

% 4) Wheel speeds
figure;
plot(t, vL); hold on;
plot(t, vR);
grid on;
xlabel('time (s)'); ylabel('speed (mm/s)');
title('Wheel speeds');
legend('left', 'right');

% 5) Battery voltage
figure;
plot(t, vbat); grid on;
xlabel('time (s)'); ylabel('battery (V)');
title('Battery voltage');
