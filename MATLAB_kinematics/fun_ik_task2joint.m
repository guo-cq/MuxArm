function q_solve = fun_ik_task2joint(q_start, Td, mode)
global robot 
% 采用基于微分运动学的通用逆运动学求解
% 求解末端位置到关节角的逆运动学(速度级)

%% 初始化参数
% 学习率
lamda = 1;
% 最大迭代次数
ilimit = 100;
delta_p=1e-10;    % 位置容许误差(mm)
delta_o=deg2rad(1e-10);  % 姿态容许误差（rad）
perr=[];
q_solve = zeros(robot.N,2);
%% 逆运动学数值迭代过程
switch mode
    case 1
        for count=1:ilimit
            if count >= ilimit
                q_solve = q_start;
                %fprintf('iteration number %d, final err %f \n',count,epo);
                % disp('达到最大迭代次数，求解失败！')
                break    
            end
            % 计算正常运动学
            Tc = fun_fk_joint2task(q_start);
            % 计算末端位姿误差(位置和姿态同时考虑)
            ep=Td(1:3,4)-Tc(1:3,4);
            eo=0.5*(cross(Tc(1:3,1),Td(1:3,1))+cross(Tc(1:3,2),Td(1:3,2))+cross(Tc(1:3,3),Td(1:3,3)));
            epo=[ep;eo];
            
            if all(abs(epo)<[ones(3,1)*delta_p;ones(3,1)*delta_o])
                %fprintf(' iteration number: %d, final err: %f \n', count, epo);
                q_solve = q_start;
                % disp('求解成功！')
                break
            end
        
            % 计算当前关节角度的雅可比
            J = fun_Jaco_joint2task(q_start, robot.l);
            % 解算构型角增量
            Jinv = pinv(J);
            deta_q = lamda*Jinv*epo;
            % 更新构型角
            dq = reshape(deta_q,[2,robot.N]);
            q_start = q_start + dq';
            for i=1:robot.N
                if abs(q_start(i,1)) > robot.thelim(2)
                    q_start(i, 1) = sign(q_start(i, 1))*robot.thelim(2);
                end
            end
        
        end
    case 2
        Td = zeros(1,3);
        pref = Td';
        for count=1:ilimit
            if count >= ilimit
                q_solve = q_start;
                %fprintf('iteration number %d, final err %f \n',count,epo);
                % disp('达到最大迭代次数，求解失败！')
                break
            end
            % 计算正常运动学
            Tc = fun_fk_joint2task(q_start);
            % 计算末端位姿误差(只考虑位置误差)
            p = Tc(1:3,4);
            perr = pref - p;
            err = norm(perr);
            if err <= 1e-3
                % fprintf(' iteration number: %d, final err: %f \n', count, err);
                q_solve = q_start;
                break
            end
            % 计算当前关节角度的雅可比
            J = fun_Jaco_joint2task(q_start, robot.l);
            % 解算构型角增量
            Jinv = pinv(J(1:3,:));
            deta_q = lamda*Jinv*perr;
            % 更新构型角
            dq = reshape(deta_q,[2,robot.N]);
            % 增加零空间随机量
            k = generate_random_angles();
            k_prime = generate_k_prime(q_start, k, 0.05*rand);
            mju = k_prime - q_start;
            r_mju = reshape(mju.', [], 1);
            n = size(J(1:3,:),2);
            I = eye(n);
            null_space_variance = (I - Jinv*J(1:3,:))*r_mju;
            r_null_space_variance = reshape(null_space_variance, 2, robot.N).';
            q_start = q_start + dq' + r_null_space_variance;
            % q_start = q_start + dq';
            for i=1:robot.N
                if abs(q_start(i,1)) > robot.thelim(2)
                    q_start(i, 1) = sign(q_start(i, 1))*robot.thelim(2);
                end
            end
        
        end

end