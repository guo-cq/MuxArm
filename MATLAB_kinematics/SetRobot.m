function SetRobot()
global robot 
%% 参数声明
% 单位mm,rad
% 臂段数量
robot = struct;
robot.N = 4; % 这个要根据实际情况来
% 每段的长度
robot.l = [405, 405, 405, 405]*1.0e-3;
robot.total_L = 1620*1.0e-3;
% 每个臂段的小节数
robot.k = 5;
% 驱动绳孔的分布半径
robot.ra1 = 33*1.0e-3;
robot.ra2 = 33*1.0e-3;
% 相同驱动绳孔半径的数量
robot.m1 = 4;
robot.m2 = 0;
% 驱动绳孔的分布角
robot.beta = 2*pi/3;
% 各臂段关节角限制
robot.thelim = pi/180.*[0, 90];
robot.philim = pi/180.*[0, 360];
end

