function q_random = generate_random_angles()
global robot 
% 随机生成关节角进行验证，确保在joint_angle_limits内
num_joints = robot.N;
thelim = robot.thelim;
philim = robot.philim;
q_random = zeros(num_joints, 2);
    for i = 1:num_joints
        % 随机生成 theta 和 phi
        q_random(i, 1) =thelim(1)+(thelim(2)-thelim(1)).*rand(1,1); % theta
        q_random(i, 2) =philim(1)+(philim(2)-philim(1)).*rand(1,1); % phi
    end
end