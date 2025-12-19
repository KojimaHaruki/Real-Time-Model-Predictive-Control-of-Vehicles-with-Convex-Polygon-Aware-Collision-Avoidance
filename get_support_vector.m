function d = get_support_vector(a, b)
    l = zeros(1, 2);
    d = zeros(1, 2);
    l = cross(a, b) * (b - a);
    d(1, 1) = -l(1, 2); 
    d(1, 2) = l(1, 1);
end