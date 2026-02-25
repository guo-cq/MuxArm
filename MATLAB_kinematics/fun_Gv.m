function [Jv_i] = fun_Gv (R_j, plcl_i, Jw_j, Jv_j, J_vk)
% *** 广义线速度求解 ***

% INPUT
% R_j: 第(i-1)的坐标旋转矩阵
% plcl_i: 第i的局部位置向量
% Jw_j: 第(i-1)的广义角速度相关的矩阵
% Jv_j: 第(i-1)的广义线速度相关的矩阵
% J_vk: 第i的局部线速度相关的雅克比矩阵

 pn = fun_cross(R_j*plcl_i);
 Jv_i = Jv_j - pn*Jw_j + R_j*J_vk;

end