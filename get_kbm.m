function [x_next,y_next,v_next,theta_next,delta_next] = get_kbm(x,y,v,theta,delta,v_dot,delta_dot,T,lf)
x_next = x + v*cos(theta)*T;
y_next = y + v*sin(theta)*T;
v_next = v + v_dot*T;
theta_next = theta + v*tan(delta)*T/lf;
delta_next = delta + delta_dot*T;
end