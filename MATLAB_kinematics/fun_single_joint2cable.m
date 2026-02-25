function dl_ij = fun_single_joint2cable(the, phi, l, i, j)
global robot
% 求解单臂段的关节角和绳索变化的关系(位置级)
% i:第几段臂；j:第几根绳索; 
% ra:驱动绳索的分布半径；m:相同分布半径的臂段数量
% input：第i臂段的关节角(the, phi)
% output: 控制第i臂段的第j根绳索的长度变化
%% 获取机械臂的已知条件
k = robot.k; % 每个臂段的小节数

%% 求解绳索长度变化
% 公式参见论文
if i <= robot.m1
    dl_ij = 2*k*sin(the/(2*k))*(l/the-robot.ra1*cos(2*pi*(i-1)/(robot.m1*3)+2*pi*(j-1)/3-phi))-l;
else
    dl_ij = 2*k*sin(the/(2*k))*(l/the-robot.ra2*cos(2*pi*(i-4)/(robot.m2*3)+2*pi*(j-1)/3-phi))-l;
end




