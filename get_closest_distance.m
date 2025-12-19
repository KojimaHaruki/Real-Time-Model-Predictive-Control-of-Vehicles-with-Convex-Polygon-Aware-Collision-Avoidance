function closest_distance = get_closest_distance(a, b, R)
    before_distance = 1e300; 
	exclude_RNo = 0; 
	for Iteration = 3:100
		closest_distance = 1e300;
		for i = 1:3
			A = R(i, :); 
            distance = norm(A); 
            if distance < closest_distance
                closest_point = A; 
                closest_distance = distance; 
                exclude_RNo = i + 2;
                if exclude_RNo > 3
                    exclude_RNo = exclude_RNo - 3;
                end
            end
            BNo = i + 1;
            if BNo > 3
                BNo = BNo - 3;
            end
			B = R(BNo, :); 
            AB = B - A; 
            AOdotAB = dot(-A, AB); 
            BOdotBA = dot(-B, -AB);
			if AOdotAB > 0 && BOdotBA > 0
				H = A + (AOdotAB / dot(AB, AB)) * AB; 
                distance = norm(H); 
				if distance < closest_distance
                    closest_point = H; 
                    closest_distance = distance; 
                    exclude_RNo = i + 2;
                    if exclude_RNo > 3
                        exclude_RNo = exclude_RNo - 3;
                    end
                end
            end
        end
		if before_distance == closest_distance 
            return
        end
		before_distance = closest_distance; 
        NewR = get_support(a, b, -closest_point);
		if R(1, :) == R(2, :) || R(1, :) == R(3, :) 
            R(1, :) = NewR; 
        else if R(2, :) == R(3, :)
            R(2, :) = NewR; 
        else 
            R(exclude_RNo, :) = NewR;
        end
    end
end