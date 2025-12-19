function vehicle_state = vehicle_state_limit(vehicle_state_new,vehicle_state_old)
            
                if vehicle_state_new(1) < 0 || vehicle_state_new(1) > 100/3.6 || vehicle_state_new(2) < -80*pi/180 || vehicle_state_new(2) > 80*pi/180 || vehicle_state_new(3) < -5  || vehicle_state_new(3) > 5
                    vehicle_state = vehicle_state_old;

                else
                    vehicle_state =vehicle_state_new;
                end