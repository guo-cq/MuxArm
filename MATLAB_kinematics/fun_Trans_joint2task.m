function T = fun_Trans_joint2task(theta, phi, l)
% 计算(i-1)^T_i的位姿变换矩阵，公式参见论文
sth = sin(theta);  cth = cos(theta);
sph = sin(phi);    cph = cos(phi);
if theta~=0
    T = [cph^2*cth+sph^2  sph*cph*(cth-1)  cph*sth  l*cph*(1-cth)/theta;
         sph*cph*(cth-1)  cph^2+sph^2*cth  sph*sth  l*sph*(1-cth)/theta;
         -cph*sth         -sph*sth         cth      l*sth/theta;
         0                0                0        1;];
else
    T = [cph^2*cth+sph^2  sph*cph*(cth-1)  cph*sth  0;
         sph*cph*(cth-1)  cph^2+sph^2*cth  sph*sth  0;
         -cph*sth         -sph*sth         cth      l;
         0                0                0        1;];
end
