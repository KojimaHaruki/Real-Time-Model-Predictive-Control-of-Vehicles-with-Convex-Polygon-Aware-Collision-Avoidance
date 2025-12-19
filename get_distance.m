function distance = get_distance(st_x, st_y, obs_x, obs_y)
    R = zeros(3, 2);
    d = [1 1];
    O = zeros(1, 2);
    a = [];
    b = [];
    for i = 1:4
        a = [a; st_x(i) st_y(i)];
        b = [b; obs_x(i) obs_y(i)];
    end
	%% Iteration 0
	R(1, :) = get_support(a, b, d); 
    if R(1, :) == O
        distance = 0.0;
        return
    end
	%% Iteration 1
	d = -R(1, :); R(2, :) = get_support(a, b, d); 
    if R(2, :) == O
        distance = 0.0;
        return
    elseif dot(R(2, :), d) < 0.0
		if norm(R(1, :)) < norm(R(2, :))
            R(3, :) = get_support(a, b, -R(1, :)); 
        else 
            R(3, :) = get_support(a, b, -R(2, :));
        end
        distance = get_closest_distance(a, b, R);
		return
    end
    d = get_support_vector(R(1, :), R(2, :)); 
	if dot(R(2, :), d) == norm(R(2, :)) * norm(d)
        R(3, :) = get_support(a, b, d); 
        distance = get_collision_depth(a, b, R);
        return 
    end
	%% Iteration 2
	R(3, :) = get_support(a, b, d); 
    if R(3, :) == O
        distance = 0.0;
        return
    elseif dot(R(3, :), d) < 0.0
        distance = get_closest_distance(a, b, R);
		return
    end
	%% Iteration 2~
	Rcross = 0.0; exclude_RNo = 0;
	for Iteration = 2:100
		IsRcrossPlus = 0; 
        for i = 1:3
            R1No = i + 1;
            if R1No > 3
                R1No = R1No - 3;
            end
            R2No = i + 2;
            if R2No > 3
                R2No = R2No - 3;
            end
			Rcross = cross(R(i, :), R(R1No, :));
			if Rcross == 0.0
                distance = get_collision_depth(a, b, R);
                return
            elseif Rcross > 0.0
                IsRcrossPlus = IsRcrossPlus + 1;
            end
			if ((R(i, 2) - R(R1No, 2)) * R(R2No, 1) +...
				(R(R1No, 1) - R(i, 1)) * R(R2No, 2) + Rcross) * Rcross < 0.0
				exclude_RNo = R2No;
            end
        end
		if IsRcrossPlus == 0 | IsRcrossPlus == 3
            distance = get_collision_depth(a, b, R);
            return 
        end
        R1No = exclude_RNo + 1;
        if R1No > 3
            R1No = R1No - 3;
        end
        R2No = exclude_RNo + 2;
        if R2No > 3
            R2No = R2No - 3;
        end
		d = get_support_vector(R(R1No, :), R(R2No, :)); 
        R(exclude_RNo, :) = get_support(a, b, d);
		if R(exclude_RNo, :) == O
            distance = 0.0;
            return
        elseif dot(R(exclude_RNo, :), d) < 0.0
            distance = get_closest_distance(a, b, R);
            return
        end
    end 
    distance = 0.0;
end