function point_distance = get_point_distance(st_x, st_y, st_alpha, st_beta, st_gamma, obs_x, obs_y, obs_alpha, obs_beta, obs_gamma)
    point_distance = [];
    for i=1:4
        distance = [];
        for j=1:4
            distance = [distance; obs_alpha(j)*st_x(i)+obs_beta(j)*st_y(i)+obs_gamma(j)];
        end
        point_distance = [point_distance; min(distance)];
    end
    for i=1:4
        distance = [];
        for j=1:4
            distance = [distance; st_alpha(j)*obs_x(i)+st_beta(j)*obs_y(i)+st_gamma(j)];
        end
        point_distance = [point_distance; min(distance)];
    end
end