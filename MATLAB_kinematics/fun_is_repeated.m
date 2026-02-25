function repeated = fun_is_repeated(q, q_set)
    % 检查矩阵 q 是否在 q_set 中已存在
    
    repeated = false;
    for k = 1:size(q_set, 3)
        if isequal(q, q_set(:, :, k))
            repeated = true;
            return;
        end
    end
end