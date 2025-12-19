function collision_depth = get_collision_depth(a, b, R)
    S = zeros(16, 2);
	collision_depth = 1e300; 
    S0No = 0; 
    S1No = 0;
	for i = 1:3
        S(i, :) = R(i, :); 
    end
	for num_S = 3:16
		collision_depth = 1e300;
		for i = 1:num_S
			A = S(i, :); 
            if norm(A) < collision_depth
                collision_depth = norm(A);
                S0No = i; 
                S1No = i + 1;
                if S1No > num_S
                    S1No = S1No - num_S;
                end
                collision_point = A;
            end
            BNo = i + 1;
            if BNo > num_S
                BNo = BNo - num_S;
            end
			B = S(BNo, :); 
            AB = B - A; 
            AOdotAB = dot(-A, AB); 
            BOdotBA = dot(-B, -AB);
			if AOdotAB > 0 & BOdotBA > 0
				H = A + (AOdotAB / norm(AB)) * AB;
				if norm(H) < Distance 
                    collision_depth = norm(H);
                    S0No = i; 
                    S1No = i + 1;
                    if S1No > num_S
                        S1No = S1No - num_S;
                    end
                    collision_point = H; 
                end
    		end
        end 
        NewS = get_support(a, b, collision_point);
		for i = 1:SNum
            if NewS == S(i, :)
                collision_depth = -collision_depth;
                return
            end
        end
		for i = SNum:-1:S1No+1
            S(i, :) = S(i - 1, :); 
            S(S1No, :) = NewS;
        end
    end
end