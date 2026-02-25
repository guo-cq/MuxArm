function pn = fun_cross (p)
% *** 叉乘操作数求解 ***

% INPUT
% p: 3*1向量

% OUTPUT
% pn: 对应的叉乘操作数

%%

 px = p(1);  py = p(2);  pz = p(3);
 pn = [0, -pz, py;
     pz, 0, -px;
     -py, px, 0];

end