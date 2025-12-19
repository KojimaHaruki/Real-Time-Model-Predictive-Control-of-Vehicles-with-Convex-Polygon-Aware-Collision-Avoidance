function [vehicle_state_kf,vehicle_state,pos_yaw_old,dT] = vs_calc(pos_yaw,pos_yaw_old,vehicle_state_old)
    postion_x = pos_yaw(1);
    postion_y = pos_yaw(2);
    yaw = pos_yaw(3);
    iframe = pos_yaw(4);
    T = pos_yaw(5);

    postion_x_old = pos_yaw_old(1);
    postion_y_old = pos_yaw_old(2);
    yaw_old = pos_yaw_old(3);
    iframe_old = pos_yaw_old(4);
    T_old = pos_yaw_old(5);

    dT = T - T_old;

    if iframe == 0
        vehicle_state_kf = [0;0;0];
        vehicle_state = [0;0;0];
        dT = 0;

    elseif iframe == iframe_old
        vehicle_state = vehicle_state_old;
        vehicle_state_kf = kalmanFilterUpdate(vehicle_state);

    else    
        v_x = (postion_x - postion_x_old)/dT;
        v_y = (postion_y - postion_y_old)/dT;

        v = sqrt(v_x^2+v_y^2);

        
    

        t_vx = v_x/v;
        t_vy = v_y/v;
        
        t_x = cos(yaw);
        t_y = sin(yaw);
        
        beta_sin = t_x*t_vy - t_y*t_vx;
        beta = asin(beta_sin);
        
        v_x_vehiclecoordinate = v_x*t_x + v_y*t_y;
        
        d_yaw = yaw - yaw_old;

            if -pi > d_yaw
                d_yaw = d_yaw +2*pi ;

            elseif d_yaw > pi 
                d_yaw = d_yaw - 2*pi;
            end
        yaw_rate = d_yaw/dT; 
        

        vehicle_state = [v_x_vehiclecoordinate;beta; yaw_rate];

        % if vehicle_state_new(3) > 10
        %     vehicle_state_new = vehicle_state_old;
            
        % end
        vehicle_state_kf = kalmanFilterUpdate(vehicle_state);
    end

     pos_yaw_old = pos_yaw;

     

    
end