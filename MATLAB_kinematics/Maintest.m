global robot 

%% 初始化参数
joint_angled = pi/180.*[15, 15
                        30, 45
                        15, 90
                        45, 45];
% 单独测试theta角求解(正确)
% joint_angled2 = pi/180.*[15, 0
%                         30, 0
%                         15, 0
%                         45, 0
%                         45, 0];
% joint_angled3 = pi/180.*[80, 20
%                         45, 135
%                         15, 275
%                         75, 60
%                         30, 30];
joint_angled = generate_random_angles();
%% 关节空间到工作空间
% 位置级正运动学
Td = fun_fk_joint2task(joint_angled);
endp0 = Td(1:3, 4);
endR0 = Td(1:3, 1:3);
% 速度级逆运动学
% q_start = generate_random_angles();
% q_solve = fun_ik_task2joint(q_start, Td);
qc = pi/180.*[10, 0
              15, 30
              15, 45
              45, 90];
q_solve = fun_iku_task2joint(qc, Td, cubeInfo, cylinderInfo, sphereInfo, 1);
T_solve = fun_fk_joint2task(q_solve);
err1 = T_solve - Td;
%% 驱动空间到关节空间
% 位置级逆运动学
% 单独测试theta角求解(正确)
% dl = fun_joint2cable(joint_angled2, robot.l);
% dl = fun_joint2cable(joint_angled3, robot.l);
dl = fun_joint2cable(joint_angled, robot.l);
% 位置级正运动学
joint_angle = fun_cable2joint(dl);
T = fun_fk_joint2task(joint_angle);
err2 = T - Td;