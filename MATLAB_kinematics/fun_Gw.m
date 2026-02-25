function [Jw_i] = fun_Gw (R_j, Jw_j, J_wk)
% *** 广义角加速度求解 ***
% dw = dJw_i * dq + Jw_i * ddq

% INPUT
% R_j: 第(i-1)的坐标旋转矩阵
% Jw_j: 第(i-1)的广义角速度相关的矩阵
% J_wk: 第i的局部角速度相关的雅克比矩阵

% OUTPUT
% Jw_i: 第i的广义角速度相关的矩阵

 Jw_i = Jw_j + R_j*J_wk;

end