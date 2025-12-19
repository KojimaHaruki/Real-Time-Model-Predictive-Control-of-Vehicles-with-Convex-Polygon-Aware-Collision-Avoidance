function st = f(states, controls,lf)
st = [
        states(3)*cos(states(4));
        states(3)*sin(states(4));
        controls(2);                        % y_dot
        states(3)/lf*sin(states(5));
        states(6);                          % theta_dot
        controls(1)                         % theta_2dot
        ]; % system r.h.s
end