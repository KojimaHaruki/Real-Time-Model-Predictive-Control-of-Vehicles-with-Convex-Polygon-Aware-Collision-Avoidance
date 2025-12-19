function object_area = get_object_area(convex_polygon)
temp_center_point = [0 0];

for i = 1:length(convex_polygon(:,1))
    temp_center_point = temp_center_point + convex_polygon(i,:);
end

center_point = temp_center_point/length(convex_polygon(:,1));

object_area = get_sum_heron_area(convex_polygon, center_point);
end