function q_solve_best = fun_iku_task2joint(qc, Td, cubeInfo, cylinderInfo, sphereInfo, choice)
% 对通用逆运动学求解的结果进行优化，得到最优解

%% 初始化参数
global robot
num_samples = 100;
solutions = [];      % 用于存储逆运动学求解集合
q_start_set = zeros(robot.N, 2);    % 用于存储随机生成的初始关节角集合
q_solve_best = zeros(robot.N, 2);
%% 随机生成初始关节角，确保在关节限制内
    while size(solutions, 3) < num_samples
        q_start = generate_random_angles(); 
        % q_start = qc;
        % 检查是否重复
        if ~fun_is_repeated(q_start, q_start_set)
            q_start_set = cat(3, q_start_set, q_start); % 添加到初始关节集合
            if choice == 1 
                % 调用逆运动学求解函数
                q_solve = fun_ik_task2joint(q_start, Td, 1);
                
                % 检查解是否有效并且不重复
                if fun_is_qsolution_flexible(q_solve,cubeInfo, cylinderInfo, sphereInfo) && ~fun_is_repeated(q_solve, solutions)
                    solutions = cat(3, solutions, q_solve); % 添加到解集合
                    % disp('解值有效！')
                end
            else
                q_solve = fun_ik_task2joint(q_start, Td, 1);
                if ~fun_is_repeated(q_solve, solutions)
                    solutions = cat(3, solutions, q_solve); % 添加到解集合
                    % disp('解值有效！')
                end
            end
        end
    end
    
    % 优化步骤：计算解集中的欧式距离
    distances = zeros(1, size(solutions, 3));
    for k = 1:size(solutions, 3)
        distances(k) = norm(solutions(:, :, k) - qc, 'fro');
    end
    
    % 找到最优解
    [~, idx] = min(distances);
    q_solve_best = solutions(:, :, idx);
end
