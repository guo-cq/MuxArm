function [the, phi] = fun_single_cable2joint(dy1, dy2, dy3, l, i)
global robot
% 求解单臂段绳索变化和关节角的关系(位置级)
% input：3根绳索的长度变化(每个臂段由3根绳索控制，穿绳孔beta=120°均匀分布)
% output：单臂段的关节角(theta, phi)
%% 计算偏转角phi

phi = atan2(-sqrt(3)*(dy2-dy3), (dy2+dy3-2*dy1));

if phi < 0 && dy2 < dy3
    phi = phi +pi;
elseif phi > 0 && dy2 > dy3
    phi = phi +pi;
elseif phi < 0 && dy2 > dy3
    phi = phi + 2*pi;
end
%% 计算弯曲角theta
if i <= robot.m1
    the = sqrt(3*(dy2-dy3)^2+3*(dy2+dy3-2*dy1)^2)*l/(robot.ra1*sqrt(1+2*cos(phi)^2)*(3*l+(dy1+dy2+dy3)));
else
    the = sqrt(3*(dy2-dy3)^2+3*(dy2+dy3-2*dy1)^2)*l/(robot.ra2*sqrt(1+2*cos(phi)^2)*(3*l+(dy1+dy2+dy3)));
end