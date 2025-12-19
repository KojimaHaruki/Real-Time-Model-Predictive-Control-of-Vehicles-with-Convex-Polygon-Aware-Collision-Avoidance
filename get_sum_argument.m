function sum_arg = get_sum_argument(pos_tp_x, pos_tp_y, ver_polygon) 
% pos_tp_x, pos_tp_y : dim = 1
% ver_polygon : dim = num_ver × 2

% 評価点を始点とした多角形頂点までの相対ベクトル
rel_vec = [];
for i=1:length(ver_polygon(:,1))+1
    if i <= length(ver_polygon(:,1))
        rel_vec = [
            rel_vec;
            ver_polygon(i,1)-pos_tp_x, ver_polygon(i,2)-pos_tp_y
            ];
    else
        rel_vec = [
            rel_vec;
            ver_polygon(1,1)-pos_tp_x, ver_polygon(1,2)-pos_tp_y
            ];
    end
end

% 相対ベクトルの正規化
% unit_vec = zeros(length(ver_polygon(:,1))+1, 2);
unit_vec = [];
for j = 1:length(ver_polygon(:,1))+1
    unit_vec = [
        unit_vec;
        1/norm(rel_vec(j,:)) * rel_vec(j,:)
        ];
end

% 偏角の総和
sum_arg = 0;
for k = 1:length(ver_polygon(:,1))
    % 単位ベクトルの外積→偏角の符号を決めるフラグ
    cross_vec = cross([unit_vec(k,:),0], [unit_vec(k+1,:),0]);
    dir_flag = cross_vec(3)/norm(cross_vec);
    
    sum_arg = sum_arg + dir_flag * acos(dot(unit_vec(k,:),unit_vec(k+1,:)));
end
end