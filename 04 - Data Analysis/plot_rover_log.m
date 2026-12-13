% plot_rover_log.m
% Bare-bones plots of one rover telemetry CSV from rover_ctl.
% Expects the 13-field log (14 columns incl. LaptopTime):
%  1 LaptopTime  2 RoverOnTime(ms)  3 Link_Lost  4 Bumper  5 Vbat(mV)
%  6 vL(mm/s)    7 vR(mm/s)         8 X(mm)      9 Y(mm)   10 Heading(deg)
% 11 RTS state   12 Bit status      13 rxOK      14 rxErr

clear; close all;

[filename,folderpath] = uigetfile('*', 'Select CSV log File');

file = fullfile(folderpath,filename);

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
BIT_Status = d(:,12);

% 1) Odometry path (home = 0,0 after SET_HOME)
figure('Name','Odometry path');
plot(x, y); hold on;
plot(0, 0, 'go');
plot(x(end), y(end), 'rx');
axis equal; grid on;
xlabel('x (mm)'); ylabel('y (mm)');
title('Odometry path');
legend('path', 'home', 'end');

% 2) Heading
figure('Name','Heading');
plot(t, hdg); grid on;
xlabel('time (s)'); ylabel('heading (deg)');
title('Heading');

% 3) RTS state, link and bump
figure('Name','RTS');
subplot(3,1,1)
stairs(t, rts);
grid on;
xlabel('time (s)'); ylabel('state / flag');
title('RTS state (0 off, 1 rotate, 2 drive, 3 arrived)');
legend('RTS State');

subplot(3,1,2)
stairs(t, link);
grid on;
xlabel('time (s)'); ylabel('state / flag');
title('Link lost (1 = True | 0 = False)');
legend('Link lost State');

subplot(3,1,3)
stairs(t, bump);
grid on;
xlabel('time (s)'); ylabel('state / flag');
title('Bumper Pressed (1 = True | 0 = False)');
legend('Bumper State');

% 4) Wheel speeds
figure('Name','Wheel speeds');
plot(t, vL); hold on;
plot(t, vR);
grid on;
xlabel('time (s)'); ylabel('speed (mm/s)');
title('Wheel speeds');
legend('left', 'right');

% 5) Battery voltage
figure('Name','Battery voltage');
plot(t, vbat); grid on;
xlabel('time (s)'); ylabel('battery (V)');
title('Battery voltage');

%6) BIT Status 
figure('Name','BIT Status');
stairs(t, BIT_Status); hold on;
grid on;
xlabel('time (s)'); ylabel('BIT Stauts');
title('BIT Status Word (Values are All Added Together)');
subtitle([" 0 = No Failed BIT, 1 = Low Battery, 2 = Left Motor Stalled ","4 = Right Motor Stalled , 8 = Link Lost , 16 = Bumper Pressed"])
legend('BIT Word Structure (0x00000)');