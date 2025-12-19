% ROSの初期化
rosinit('http://192.168.0.103:11311/');

node = robotics.ros.Node('node');
sub = robotics.ros.Subscriber(node,'/motor_signal003', 'custom_pkg/control_signal', @echoCallback);
pub = robotics.ros.Publisher(node,'/control_signal003','custom_pkg/control_signal');
msg = rosmessage(pub);

accel_1 =0;
steer_1 =0;

rate = robotics.ros.Rate(node,100);
count = 0;
while(count < 1000)
    accel_1 = accel_1 +1;
    steer_1 = steer_1 +1;

    msg.Accel = accel_1;
    msg.Steer = steer_1;
    send(pub,msg);

    waitfor(rate);
    count = count+1;

end

rosshutdown;
function echoCallback(~, msg)
    disp(['Received steer: ', num2str(msg.Steer)]);
end