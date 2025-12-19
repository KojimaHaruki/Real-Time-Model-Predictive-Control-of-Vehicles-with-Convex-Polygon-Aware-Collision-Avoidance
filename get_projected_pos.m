function projected_vector = get_projected_pos(q, size)
A = [
    cos(pi/4) -sin(pi/4);
    sin(pi/4) cos(pi/4)
    ];
p_obs = q';
e = [
    cos(0);
    sin(0);
    ];
tf_square = A*(p_obs - (size(1)-size(2)) / size(1)*dot(p_obs,e)*e);

projected_vector = [
    (sqrt(tf_square(1)^2) + sqrt(tf_square(2)^2))/sqrt(tf_square(1)^2 + tf_square(2)^2) * tf_square(1);
    (sqrt(tf_square(1)^2) + sqrt(tf_square(2)^2))/sqrt(tf_square(1)^2 + tf_square(2)^2) * tf_square(2)
    ];

end