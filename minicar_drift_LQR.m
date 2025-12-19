clear 
close all
clc



T = 0.01;  %制御周期
N = 50;    %ステップ数

g = 9.8;      %重力加速度
m = 1.98;     %重量
Iz = 0.0234;    %慣性モーメント
a = 0.147;     %中心から前輪
b = 0.107;     %中心から後輪
L = a+b;      %前輪から後輪
mu = 0.25;    %摩擦係数
CaF = 30; %前輪タイヤスティフネス
CaR = 30; %後輪タイヤスティフネス
FzF = b*m*g/L;%前方荷重
FzR = a*m*g/L;%後方荷重


%ドリフトのリファレンス状態
beta_eq = -26.4*pi/180;
Vx_eq = 1.1;
r_eq = 1.9;
delta_eq = -12*pi/180;
F_eq = 0.8;

% Input constraints(制約条件)
delta_max = 35*pi/180; delta_min = -delta_max;
FxR_max = m*g*mu; FxR_min = -FxR_max;

syms Vx Beta r delta FxR
states = [Vx;Beta;r]; dim_x = length(states);
controls = [delta;FxR]; dim_u = length(controls);


Kw = [0.376307439744550 ,-1.68152451095833,0.295894164326759];



%----------------------------------------------
% ALL OF THE ABOVE IS JUST A PROBLEM SET UP


% THE SIMULATION LOOP SHOULD START FROM HERE
%-------------------------------------------
%これより下で実機実験をする


%-------rosノード立ち上げ-------------------------------------------
rosinit('http://192.168.0.103:11311');
node = robotics.ros.Node('controller');

Sub = robotics.ros.Subscriber(node,'/motor_signal003','custom_pkg/control_signal',@chatterCallback);
pub = robotics.ros.Publisher(node,'/control_signal003','custom_pkg/control_signal');
msg = rosmessage(pub);



%---------natnetの接続(mocap)--------------------------------------------------------------

%natnetsdk
% create an instance of the natnet client class
fprintf( 'Creating natnet class object\n' )
natnetclient = natnet;

% connect the client to the server (multicast over local loopback) -
% modify for your network
fprintf( 'Connecting to the server\n' )
natnetclient.HostIP = '192.168.0.102';
natnetclient.ClientIP = '192.168.0.105';
natnetclient.ConnectionType = 'Multicast';
natnetclient.connect;
if ( natnetclient.IsConnected == 0 )
    fprintf( 'Client failed to connect\n' )
    fprintf( '\tMake sure the host is connected to the network\n' )
    fprintf( '\tand that the host and client IP addresses are correct\n\n' ) 
    return
end

%------------------------------------------------------------------------

t0 = 0; %現時刻
vehiclestates_kf = [0.0; 0*pi/180; 0]; %車両状態（カルマンフィルタ）
vehiclestates =vehiclestates_kf;%車両状態
u  = [0;0];
u1 = [20*pi/180 ; 0.5];%プレ走行
u2 = [20*pi/180;1.5];%フルスロットル
vehiclestates_eq = [Vx_eq; beta_eq; r_eq]; %reference posture;リファレンス状態
u_eq =[delta_eq;F_eq] ;%リファレンス入力

pre_sim = 200; 
total_sim = 500;

vehiclestates_kf_all = zeros(3,total_sim);
vehiclestates_all = zeros(3,total_sim);
input_all = zeros(2,total_sim);
t = zeros(1,total_sim);
vehicle_position_all = zeros(5,total_sim); %mocapからの情報の保存
driving_mode = zeros(1,total_sim);
minicar_motor = zeros(3,total_sim);

vehicle_position_old = [0;0;0;0;0];

count = 1;


%入力のパブリッシュ----------------------------------------------------
steer = u1(1)* 180/ pi;
steer_pwm_cmd = 0.0155738863665622 * steer^3 - 0.0486958509672695 * steer^2 + 18.1629833664192 * steer ;
speed_pwm_cmd = u1(2)*100;
data_pub = [speed_pwm_cmd,steer_pwm_cmd];
msg.Data = single(data_pub);
send(pub,msg);
%--------------------------------------------------------------------

pause(0.5);




rate = robotics.ros.Rate(node,100);

% while(count < pre_sim_tim+1)
    

%     % Apply the control and shift the solution(車両情報の取得)------------
%     data_natnet = natnetclient.getFrame; % method to get current frame
%     pos_x = data_natnet.RigidBodies(1).x;
%     pos_y = data_natnet.RigidBodies(1).y;
%     qx = data_natnet.RigidBodies(1).qx;
%     qy = data_natnet.RigidBodies(1).qy;
%     qz = data_natnet.RigidBodies(1).qz;
%     qw = data_natnet.RigidBodies(1).qw;
%     q = quaternion(qx,qy,qz,qw);
%     yaw_natnet = make_yaw(q,qRot);
%     T_natnet =  data_natnet.fTimestamp;
%     iframe0 = data_natnet.iFrame;

%     vehicle_position(1) = 0.5*pos_x;
%     vehicle_position(2) = 0.5*pos_y;
%     vehicle_position(3) = yaw_natnet;
%     vehicle_position(4) = iframe0;
%     vehicle_position(5) = T_natnet;

%     %--------------------------------------------------------------------
%     % Apply the control and shift the solution
%     [vehiclestates_kf,vehiclestates,vehicle_position_old,dT] = vs_calc(vehicle_position,vehicle_position_old,vehiclestates);

%     vehiclestates_kf_all(:,count) = vehiclestates_kf;
%     vehiclestates_all(:,count) = vehiclestates;
%     t0 = t0 + dT;
%     t(count) = t0;
%     vehicle_position_all(:,count) = vehicle_position;
%     input_all(:,count)= u1;
%     driving_mode(count)=0;
%     count = count + 1;

%     waitfor(rate);
     
% end


while(count < total_sim+1)

   

    % Apply the control and shift the solution(車両情報の取得)------------
    data_natnet = natnetclient.getFrame; % method to get current frame
    pos_x = data_natnet.RigidBodies(1).x;
    pos_y = data_natnet.RigidBodies(1).y;
    qx = data_natnet.RigidBodies(1).qx;
    qy = data_natnet.RigidBodies(1).qy;
    qz = data_natnet.RigidBodies(1).qz;
    qw = data_natnet.RigidBodies(1).qw;
    q = quaternion(qx,qy,qz,qw);
    yaw_natnet = make_yaw(q,qRot);
    T_natnet =  data_natnet.fTimestamp;
    iframe0 = data_natnet.iFrame;

    vehicle_position(1) = 0.5*pos_x;
    vehicle_position(2) = 0.5*pos_y;
    vehicle_position(3) = yaw_natnet;
    vehicle_position(4) = iframe0;
    vehicle_position(5) = T_natnet;

    %--------------------------------------------------------------------
    % Apply the control and shift the solution
    [vehiclestates_kf,vehiclestates,vehicle_position_old,dT] = vs_calc(vehicle_position,vehicle_position_old,vehiclestates);


   %制御入力の計算
   if count < pre_sim + 1
        driving_mode(count)=0;
        u = u1;
   else
        if abs(vehiclestates_kf(2)) < 10*pi/180
            driving_mode(count)=1;
            u = u2;

        else
            driving_mode(count)=2;
            u(1) = - Kw * (vehiclestates_kf - vehiclestates_eq)+u_eq(1);
            u(2) = 1.0;

        end
    end




    %入力のパブリッシュ----------------------------------------------------
    steer = u(1)* 180/ pi;
    steer_pwm_cmd = 0.0155738863665622 * steer^3 - 0.0486958509672695 * steer^2 + 18.1629833664192 * steer ;
    speed_pwm_cmd = u(2)*100;
    data_pub = [speed_pwm_cmd,steer_pwm_cmd];
    msg.Data = single(data_pub);
    send(pub,msg);
    %--------------------------------------------------------------------

   
   vehiclestates_kf_all(:,count) = vehiclestates_kf;
   vehiclestates_all(:,count) = vehiclestates;
   t0 = t0 +dT;
   t(count+1) = t0;
   vehicle_position_all(:,count) = vehicle_position;
   input_all(:,count)= u;
    
   minicar_motor(1,count) = motor_minicar;
   minicar_motor(2,count) = servo_minicar;
   minicar_motor(3,count) = time_minicar;
   
   count = count + 1;

   waitfor(rate);
     
end

    data_pub = [0,0];
    msg.Data = single(data_pub);
    send(pub,msg);

rosshutdown;


%%figure
figure(100);
subplot(5,1,1)
hold on;
for i = 1:length(t)-1
    if driving_mode(i) == 1
        area(t(i:i+1),[max(vehiclestates_kf_all(1,:)) max(vehiclestates_kf_all(1,:))],'FaceColor',[0.9,0.9,0.9],'EdgeColor','none','BaseValue',min(vehiclestates_kf_all(1,:)));
    end
end
hold on;
for i = 1:length(t)-1
    if driving_mode(i) == 2
        area(t(i:i+1),[max(vehiclestates_all(1,:)) max(vehiclestates_all(1,:))],'FaceColor',[0.8,0.8,0],'EdgeColor','none','BaseValue',min(vehiclestates_all(1,:)));
    end
end
hold on;
vx_fig=plot(t,vehiclestates_all(1,1:end),'r','Linewidth',2);
vx_ekf_fig=plot(t,vehiclestates_kf_all(1,1:end),'k','Linewidth',2);
vx_eq_fig = plot(t,ones(total_sim, 1)*Vx_eq,':r','Linewidth',1.5);
xlabel('time(s)');
ylabel('V_x(m/s)');
legend([vx_fig,vx_kf_fig,vx_eq_fig],{'V_x','V_{xekf}','V_x^{eq}'});
hold on

subplot(5,1,2)
hold on;
for i = 1:length(t)-1
    if driving_mode(i) == 1
        area(t(i:i+1),[max(vehiclestates_kf_all(2,:))*180/pi max(vehiclestates_kf_all(2,:))*180/pi],'FaceColor',[0.9,0.9,0.9],'EdgeColor','none','BaseValue',min(vehiclestates_kf_all(2,:))*180/pi);
    end
end
hold on;
for i = 1:length(t)-1
    if driving_mode(i) == 2
        area(t(i:i+1),[max(vehiclestates_all(2,:))*180/pi max(vehiclestates_all(2,:))*180/pi],'FaceColor',[0.8,0.8,0],'EdgeColor','none','BaseValue',min(vehiclestates_all(2,:))*180/pi);
    end
end
hold on;
beta_fig=plot(t,vehiclestates_all(2,1:end)*180/pi,'r','Linewidth',2);
beta_ekf_fig = plot(t,vehiclestates_kf_all(2,1:end)*180/pi,'k','Linewidth',2);
beta_eq_fig = plot(t,ones(total_sim, 1)*beta_eq*180/pi,':r','Linewidth',1.5);
xlabel('time(s)');
ylabel('Beta(degree)');
legend([beta_fig,beta_kf_fig,beta_eq_fig],{'Beta','Beta^{ekf}','Beta^{eq}'});
hold on 

subplot(5,1,3)
hold on;
for i = 1:length(t)-1
    if driving_mode(i) == 1
        area(t(i:i+1),[max(maxvehiclestates_kf_all(3,:)) max(vehiclestates_kf_all(3,:))],'FaceColor',[0.9,0.9,0.9],'EdgeColor','none','BaseValue',min(vehiclestates_kf_all(3,:)));
    end
end
hold on;
for i = 1:length(t)-1
    if driving_mode(i) == 2
        area(t(i:i+1),[max(vehiclestates_all(3,:)) max(vehiclestates_all(3,:))],'FaceColor',[0.8,0.8,0],'EdgeColor','none','BaseValue',min(vehiclestates_all(3,:)));
    end
end
hold on;
yawrate_fig = plot(t,vehiclestates(3,1:end),'r','Linewidth',2);
yawrate_ekf_fig = plot(t,vehiclestates_kf_all(3,1:end),'k','Linewidth',2);
yawrate_eq_fig = plot(t,ones(total_sim, 1)*r_eq,':r','Linewidth',1.5);
xlabel('time(s)');
ylabel('yaw rate(rad/s)');
legend([yawrate_fig,yawrate_kf_fig,yawrate_eq_fig],{'r','r^{ekf}','r^{eq}'});

subplot(5,1,4)
hold on;
for i = 1:length(t)-1
    if driving_mode(i) == 1
        area(t(i:i+1),[max(input_all(1,:)) max(input_all(1,:))],'FaceColor',[0.9,0.9,0.9],'EdgeColor','none','BaseValue',min(input_all(1,:)));
    end
end
hold on;
for i = 1:length(t)-1
    if driving_mode(i) == 2
        area(t(i:i+1),[max(input_all(1,:)) max(input_all(1,:))],'FaceColor',[0.8,0.8,0],'EdgeColor','none','BaseValue',min(input_all(1,:)));
    end
end
hold on;
steer_fig = plot(t(1:end),input_all(1,:)*180/pi,'b');
steer_minicar_fig = plot(t(1:end),minicar_motor(1,:)*180/pi,'b');
xlabel('time(s)');
ylabel('delta(degree)');
legend([steer_fig,steer_minicar_fig],{'steer','steer_minicar'});

subplot(5,1,5)

plot(t(1:end),input_all(2,:),'b');
xlabel('time(s)');
ylabel('F_{xR}(N)');
grid on;


