clc
clear all

m=2.160;
l=0.225;
g=9.81;

d2=0.1;               %hava direnci kg/s
d=0.00006194;         %sürüklenme torku kgm2/s2
d1=7.5*10-7;           %tezden alýndý Nms2

b1=(m*g/4)*(260^2);      %itki katsayýsý kgm
b=0.04439;               %pervane atalet mom kgm2
b2=31.3*10-5;               %bir tezden alýndý Nms2

Jr=0.00005001; %->X,Y  0.00008474->z

Ax=0;
Ay=0;
Az=0;

Ixxa=0.0391;    
Ixx=0.050085919*2;

Iyya=0.0391;     
Iyy=0.04440336*2;

Izza=0.0364;     
Izz=0.03208625*2;

sim('Lotus_Usman')
