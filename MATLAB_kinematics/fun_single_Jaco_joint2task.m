function [A, B] = fun_single_Jaco_joint2task(theta, phi)
% 计算单臂段关节角到末端的齐次位姿矩阵对theta和phi的偏导
sth = sin(theta);  cth = cos(theta);
sph = sin(phi);    cph = cos(phi);

nx1 = -cph^2*sth;
nx2 = sin(2*phi)*(1-cth);
ny1 = -sph*cph*sth;
ny2 = cos(2*phi)*(cth-1);
nz1 = -cph*cth;
nz2 = sph*sth;

ox1 = -sph*cph*sth;
ox2 = cos(2*phi)*(cth-1);
oy1 = -sph^2*sth;
oy2 = sin(2*phi)*(cth-1);
oz1 = -sph*cth;
oz2 = -cph*sth;

ax1 = cph*cth;
ax2 = -sph*sth;
ay1 = sph*cth;
ay2 = cph*sth;
az1 = -sth;
az2 = 0;

px1 = l*cph*sth/theta - l*cph*(1-cth)/(theta^2);
px2 = -l*sph*(1-cth)/theta;
py1 = l*sph*sth/theta - l*sph*(1-cth)/(theta^2);
py2 = l*cph*(1-cth)/theta;
pz1 = l*cth/theta - l*sth/(theta^2);
pz2 = 0;

% 关于theta的矩阵
A = [nx1 ox1 ax1 px1;
  ny1 oy1 ay1 py1;
  nz1 oz1 az1 pz1;
  0   0   0   0;];

% 关于phi的矩阵
B = [nx2 ox2 ax2 px2;
  ny2 oy2 ay2 py2;
  nz2 oz2 az2 pz2;
  0   0   0   0;];

end