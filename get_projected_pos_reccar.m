function projected_pos_car = get_projected_pos_reccar(st, obs_x, obs_y, l_car, w_car, lf, vehicle_model)


%function projected_pos_car = get_projected_pos_reccar(st, obs_x, obs_y, l_car, w_car, lf, vehicle_model)
if vehicle_model == 1
    tf_square = [
        cos(pi/4 - st(4)) * ((obs_x - st(1)) - (l_car-w_car) / l_car * ((obs_x - st(1)) * cos(st(4)) + (obs_y - st(2)) * sin(st(4))) * cos(st(4))) ...
        - sin(pi/4 - st(4)) * ((obs_y - st(2)) - (l_car-w_car) / l_car * ((obs_x - st(1)) * cos(st(4)) + (obs_y - st(2)) * sin(st(4))) * sin(st(4)));
        sin(pi/4 - st(4)) * ((obs_x - st(1)) - (l_car-w_car) / l_car * ((obs_x - st(1)) * cos(st(4)) + (obs_y - st(2)) * sin(st(4))) * cos(st(4))) ...
        + cos(pi/4 - st(4)) * ((obs_y - st(2)) - (l_car-w_car) / l_car * ((obs_x - st(1)) * cos(st(4)) + (obs_y - st(2)) * sin(st(4))) * sin(st(4)))
        ];
elseif vehicle_model == 2 || vehicle_model == 3
    A = [
        cos(pi/4 - st(4)) -sin(pi/4 - st(4));
        sin(pi/4 - st(4)) cos(pi/4 - st(4))
        ];
    p_obs = [
        obs_x - (st(1)+lf/2*cos(st(4)));
        obs_y - (st(2)+lf/2*sin(st(4)));
        ];
    e = [
        cos(st(4));
        sin(st(4));
        ];
    tf_square = A*(p_obs - (l_car-w_car) / l_car*dot(p_obs,e)*e);
end

projected_pos_car = [
        (sqrt(tf_square(1)^2) + sqrt(tf_square(2)^2))/sqrt(tf_square(1)^2 + tf_square(2)^2) * tf_square(1);
        (sqrt(tf_square(1)^2) + sqrt(tf_square(2)^2))/sqrt(tf_square(1)^2 + tf_square(2)^2) * tf_square(2)
        ];

end