clear; 
close all;

% vehicle model params
[x_0, y_0, v_0, phi_0] = deal(0, 0, 0, 0);
dt = 0.05;
v_target = 5;
% route = [
%      0,   0;
%     10,   0;
%     20,  10;
%     30,  10;
%     40,   0;
%     50,   0
% ];
vehicle_length = 2.7;

% K_route = 1;
% K_phi = 1;
% K_vel = 1;

K_route = 0.2; 

K_P_phi   = 1;
K_I_phi = 0;

K_P_vel   = 1;
K_I_vel = 0.2;

K_P_yaw_rate = 2.0;
K_I_yaw_rate = 0.5;

yaw_rate_max = 0.4;
yaw_rate_min = -yaw_rate_max;