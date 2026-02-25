function J_vk = fun_single_Jaco_vk(theta, phi, l)
% 求解局部线速度
cth = cos(theta); sth = sin(theta);
cph = cos(phi); sph = sin(phi);
if theta ~=0
    a11 = l*cph*sth/theta - l*cph*(1-cth)/(theta^2);
    a12 = -l*sph*(1-cth)/theta;
    a21 = l*sph*sth/theta - l*sph*(1-cth)/(theta^2);
    a22 = l*cph*(1-cth)/theta;
    a31 = l*cth/theta - l*sth/(theta^2);
    a32 = 0;
else
    a11 = cph*l/2;
    a12 = 0;  
    a21 = sph*l/2;  
    a22 = 0;
    a31 = 0;  
    a32 = 0;    
end

J_vk = [a11, a12;
        a21, a22;
        a31, a32];

end