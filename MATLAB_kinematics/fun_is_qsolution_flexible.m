function valid = fun_is_qsolution_flexible(q, cubeInfo, cylinderInfo, sphereInfo)
global robot 

% 验证解是否在关节限制范围内
    valid = true;
    if ~cubeInfo.exist
        for i = 1:robot.N
            theta = q(i, 1);
            phi = q(i, 2);
            if theta < robot.thelim(1) || theta > robot.thelim(2) || ...
               phi < robot.philim(1) || phi > robot.philim(2)
                valid = false;
                break;
            end
        end
    end

end





