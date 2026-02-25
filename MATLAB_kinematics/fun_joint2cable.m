function dl = fun_joint2cable(joint_angle, l)
global robot
% 计算关节空间到驱动空间的位置级运动学
% N:臂段的个数;i:第几段臂；j:第几根绳索;
% 已知：已知各臂段的弯曲偏转角(the1,phi1; the2,phi2; ...; theN,phiN)
% 求解各驱动绳索的长度变化量
dl = zeros(robot.N, 3);
%% 计算各驱动绳索的长度变化

for j=1:3
    for i=1:robot.N
        for n=1:i
            the = joint_angle(n, 1);
            phi = joint_angle(n, 2);
            dll = fun_single_joint2cable(the, phi, l(n), i, j);
            dl(i, j) = dl(i, j) + dll;
        end
    end
end
end
