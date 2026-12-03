clc;
clear all;

m=2.160;
l=0.225;
g=9.81;

Ixx=0.050085919*2;
Iyy=0.04440336*2;
Izz=0.03208625*2;

% Kp_phi=1;
% Ki_phi=0;
% Kd_phi=0;
% 
% Kp_theta=1;
% Ki_theta=1;
% Kd_theta=1;
% 
% Kp_psi=1;
% Ki_psi=1;
% Kd_psi=1;

sim('Lotus_1')
% sim('Lotus_pid')
% sim('Lotus_BlokPid')