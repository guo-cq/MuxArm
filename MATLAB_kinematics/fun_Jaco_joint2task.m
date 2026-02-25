function J = fun_Jaco_joint2task(joint_angle, l)
% 求解关节角速度和末端角速度/线速度的雅可比矩阵
% 关节空间到末端位置的速度级雅可比矩阵
%% 获取各臂段的关节角(theta,phi)
the1 = joint_angle(1,1); the2 = joint_angle(2,1); the3 = joint_angle(3,1); the4 = joint_angle(4,1); 
% the5 = joint_angle(5,1);
phi1 = joint_angle(1,2); phi2 = joint_angle(2,2); phi3 = joint_angle(3,2); phi4 = joint_angle(4,2); 
% phi5 = joint_angle(5,2);
%% 齐次坐标矩阵求解,得到局部旋转矩阵和位置向量
R0 = eye(3);
T01 = fun_Trans_joint2task(the1, phi1, l(1));
R1 = T01(1:3, 1:3);   pl1 = T01(1:3, 4);
T12 = fun_Trans_joint2task(the2, phi2, l(2));
R2 = T12(1:3, 1:3);   pl2 = T12(1:3, 4);
T23 = fun_Trans_joint2task(the3, phi3, l(3));
R3 = T23(1:3, 1:3);   pl3 = T23(1:3, 4);
T34 = fun_Trans_joint2task(the4, phi4, l(4));
R4 = T34(1:3, 1:3);   pl4 = T34(1:3, 4);
% T45 = fun_Trans_joint2task(the5, phi5, l(5));
% R5 = T45(1:3, 1:3);   pl5 = T45(1:3, 4);

R01 = R0*R1;
R02 = R01*R2;
R03 = R02*R3;
R04 = R03*R4;
% R05 = R04*R5; 
%% 角速度相关雅可比矩阵
wl_1 = fun_single_Jaco_wk(the1, phi1); wl_2 = fun_single_Jaco_wk(the2, phi2); wl_3 = fun_single_Jaco_wk(the3, phi3);
wl_4 = fun_single_Jaco_wk(the4, phi4); 
% wl_5 = fun_single_Jaco_wk(the5, phi5);
wl_1 = [wl_1, zeros(3,2*3)];
wl_2 = [zeros(3,2*1), wl_2, zeros(3,2*2)];
wl_3 = [zeros(3,2*2), wl_3, zeros(3,2*1)];
wl_4 = [zeros(3,2*3), wl_4];
% wl_4 = [zeros(3,2*3), wl_4, zeros(3,2*1)];
% wl_5 = [zeros(3,2*4), wl_5];
%% 线速度相关雅可比矩阵
vl_1 = fun_single_Jaco_vk(the1, phi1, l(1)); vl_2 = fun_single_Jaco_vk(the2, phi2, l(2)); vl_3 = fun_single_Jaco_vk(the3, phi3, l(3));
vl_4 = fun_single_Jaco_vk(the4, phi4, l(4)); 
% vl_5 = fun_single_Jaco_vk(the5, phi5, l(5));
vl_1 = [vl_1, zeros(3,2*3)];
vl_2 = [zeros(3,2*1), vl_2, zeros(3,2*2)];
vl_3 = [zeros(3,2*2), vl_3, zeros(3,2*1)];
vl_4 = [zeros(3,2*3), vl_4];
% vl_4 = [zeros(3,2*3), vl_4, zeros(3,2*1)];
% vl_5 = [zeros(3,2*4), vl_5];
%% 求解广义角速度和角加速度相关矩阵
w_0 = zeros(3,2*4);

[w_1] = fun_Gw(R0, w_0, wl_1);
[w_2] = fun_Gw(R01, w_1, wl_2);
[w_3] = fun_Gw(R02, w_2, wl_3);
[w_4] = fun_Gw(R03, w_3, wl_4);
% [w_5] = fun_Gw(R04, w_4, wl_5);
%% 求解广义线速度和线加速度相关矩阵
v_0 = zeros(3,2*4);

[v_1] = fun_Gv(R0, pl1, w_0, v_0, vl_1); 
[v_2] = fun_Gv(R01, pl2, w_1, v_1, vl_2); 
[v_3] = fun_Gv(R02, pl3, w_2, v_2, vl_3); 
[v_4] = fun_Gv(R03, pl4, w_3, v_3, vl_4); 
% [v_5] = fun_Gv(R04, pl5, w_4, v_4, vl_5); 

%% 得到雅可比矩阵
J = [v_4; w_4];












