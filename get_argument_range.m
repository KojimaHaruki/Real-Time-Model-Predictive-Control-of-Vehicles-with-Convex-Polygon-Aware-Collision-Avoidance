function argument_range = get_argument_range(st_x, st_y, obs_x, obs_y)
    theta = [];
    phi = [];
    % norm = [];
    for i=1:length(st_x)
        for j=1:length(obs_x)
            x_dif = st_x(i) - obs_x(j); 
            y_dif = st_y(i) - obs_y(j);
            theta_tmp = atan2(y_dif, x_dif);
            theta = [theta; theta_tmp];
            phi_tmp = mod(theta_tmp + 2*pi, 2*pi);
            phi = [phi; phi_tmp];
            % norm_tmp = x_dif * x_dif + y_dif * y_dif;
            % norm = [norm; norm_tmp];
        end
    end
    % min_norm = min(norm);
    argument_range = min(max(theta)-min(theta),max(phi)-min(phi));
end