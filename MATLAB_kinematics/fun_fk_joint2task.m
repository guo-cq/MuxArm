function Toolend = fun_fk_joint2task(joint_angle)
global robot
% 求解关节空间到操作空间的位置级正运动学
% 即：已知各臂段的弯曲偏转角(the1,phi1; the2,phi2; ...; theN,phiN)
% 求解末端位姿矩阵

%% 获取各臂段的弯曲偏转角（关节转角）
the = zeros(robot.N,1);
phi = zeros(robot.N,1);
for i = 1:robot.N
    the(i) = joint_angle(i, 1);
    phi(i) = joint_angle(i, 2);
end
%% 求解(i-1)^T_i的齐次变换矩阵
T01 = fun_Trans_joint2task(the(1), phi(1), robot.l(1));
T12 = fun_Trans_joint2task(the(2), phi(2), robot.l(2));
T23 = fun_Trans_joint2task(the(3), phi(3), robot.l(3));
T34 = fun_Trans_joint2task(the(4), phi(4), robot.l(4));
% T45 = fun_Trans_joint2task(the(5), phi(5), robot.l(5));
%% 求解基坐标系到末端坐标系的齐次变换矩阵
% T05 = T01 * T12 * T23 * T34 * T45;
T04 = T01 * T12 * T23 * T34;
ep = T04(1:3, 4);
eR = T04(1:3, 1:3);
Toolend = T04;

