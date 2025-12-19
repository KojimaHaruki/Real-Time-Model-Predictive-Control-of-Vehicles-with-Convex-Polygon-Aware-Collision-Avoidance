function [st_x, st_y] = get_rec_vertex(st, l_car, w_car, overhang, margin, vehicle_model)

    st_x = [];
    st_y = [];
    st_xy = [];

    if vehicle_model == 1
        vector = [-l_car/2-margin -l_car/2-margin  l_car/2+margin l_car/2+margin;
                   w_car/2+margin -w_car/2-margin -w_car/2-margin w_car/2+margin];
    elseif vehicle_model == 2 || vehicle_model == 3
        vector = [-overhang-margin -overhang-margin l_car-overhang+margin l_car-overhang+margin;
             w_car/2+margin  -w_car/2-margin -w_car/2-margin w_car/2+margin];
    end
          
    R = [cos(st(4)) -sin(st(4));
         sin(st(4)) cos(st(4))];
     
    for k = 1:4
        st_xy = [st(1); st(2)] + R * vector(:,k);
        st_x = [st_x; st_xy(1)];
        st_y = [st_y; st_xy(2)]; 
    end
end