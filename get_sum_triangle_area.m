function sum_heron_area = get_sum_triangle_area(convex_polygon, target_point)
% convex_polygon : num_vertex Å~ 2
% target_point   : 1 Å~ 2

num_side = length(convex_polygon(:,1)); % ì ëÃÇÃï”ÇÃêî
ver_plygn = [convex_polygon; convex_polygon(1,:)];

sum_heron_area = 0;

for i = 1:num_side
    temp_a = target_point - ver_plygn(i,:);
    temp_b = target_point - ver_plygn(i+1,:);
    temp_c = ver_plygn(i+1,:) - ver_plygn(i,:);
    
    a = sqrt(temp_a(1)^2 + temp_a(2)^2);
    b = sqrt(temp_b(1)^2 + temp_b(2)^2);
    c = sqrt(temp_c(1)^2 + temp_c(2)^2);
    
    s = (a + b + c)/2;
    
    S = sqrt(s * (s - a) * (s - b) * (s - c));
    
    sum_heron_area = sum_heron_area + S;
end

end