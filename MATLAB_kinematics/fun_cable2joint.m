function joint_angle = fun_cable2joint(dl)
global robot
% 计算驱动空间到关节空间位置级运动学
% 已知：驱动绳索变化量dl(i,j)
% 求解：各臂段的关节角/弯曲偏转角(the1,phi1;the2,phi2;...;theN,phiN)

dy = dl;
the = zeros(robot.N,1);
phi = zeros(robot.N,1);
dlc = zeros(robot.N,3);
joint_angle = zeros(robot.N, 2);
%% 求解各臂段关节角
for i = 1:robot.N
    if i == 1
        [the(i), phi(i)] = fun_single_cable2joint(dl(i, 1), dl(i, 2), dl(i, 3), robot.l(i), i);
    else
        for n = 1:i-1
            for j = 1:3
                dlc(n, j) = fun_single_joint2cable(the(n), phi(n), robot.l(n), i, j);
                dy(i, j)=dy(i, j)-dlc(n, j);
            end
        end
        [the(i), phi(i)] = fun_single_cable2joint(dy(i, 1), dy(i, 2), dy(i, 3), robot.l(i), i);
        if i <= robot.m1
            phi(i) = 2*pi*(i-1)/(3*robot.m1) + phi(i);
        else
            phi(i) = 2*pi*(i-4)/(3*robot.m2) + phi(i);
        end
        if phi(i) >= 2*pi
            phi(i) = phi(i) - 2*pi;
        end
    end
    joint_angle(i, 1) = the(i);
    joint_angle(i, 2) = phi(i);
end


