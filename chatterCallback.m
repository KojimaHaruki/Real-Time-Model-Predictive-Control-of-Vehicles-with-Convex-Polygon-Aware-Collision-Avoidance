function chatterCallback(~, msg)
    global time_minicar motor_minicar servo_minicar; 
    time_minicar = msg.Header;
    motor_minicar = msg.Accel;
    servo_minicar = msg.Steer;
end