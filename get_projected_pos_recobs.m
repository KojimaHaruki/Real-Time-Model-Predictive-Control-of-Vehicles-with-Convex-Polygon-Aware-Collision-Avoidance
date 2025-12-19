function projected_pos_obs = get_projected_pos_recobs(obs_0, st_x, st_y, obs_size)
obs_theta = 0;
if obs_size(1) < obs_size(2)
    obs_theta = pi/2;
end

tf_square_car = [];
phi = [];
projected_pos_obs = [];

for k = 1:4
    
    A = [
        cos(pi/4 - obs_theta) -sin(pi/4 - obs_theta);
        sin(pi/4 - obs_theta) cos(pi/4 - obs_theta)
        ];
    p_obs = [
        st_x(k) - obs_0(1);
        st_y(k) - obs_0(2);
        ];
    e = [
        cos(obs_theta);
        sin(obs_theta);
        ];
    l_obs = max(obs_size);
    w_obs = min(obs_size);
    temp_tf_square_car = A*(p_obs - (l_obs-w_obs) / l_obs*dot(p_obs,e)*e);
    temp_tf_square_car(1) = temp_tf_square_car(1)^2/sqrt(temp_tf_square_car(1)^2);
    tf_square_car = [
        tf_square_car;
        temp_tf_square_car
        ];    
    
    projected_pos_obs = [
            projected_pos_obs;
            (sqrt(tf_square_car(k*2-1)^2)+sqrt(tf_square_car(k*2)^2))/sqrt(tf_square_car(k*2-1)^2 + tf_square_car(k*2)^2) * tf_square_car(k*2-1);
            (sqrt(tf_square_car(k*2-1)^2)+sqrt(tf_square_car(k*2)^2))/sqrt(tf_square_car(k*2-1)^2 + tf_square_car(k*2)^2) * tf_square_car(k*2)
            ];
end

end