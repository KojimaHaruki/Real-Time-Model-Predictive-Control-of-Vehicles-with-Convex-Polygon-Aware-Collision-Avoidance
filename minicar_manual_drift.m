clear 
close all
clc


input_mpc = readmatrix('input_ekf.csv');
%CasADi v3.4.5
% addpath('C:\Users\suzlab\casadi-3.6.5-windows64-matlab2018b')
% import casadi.*

T = 0.02;  %制御周期
N = 50;    %ステップ数

% Input constraints(制約条件)
% delta_max = 35*pi/180; delta_min = -delta_max;
% FxR_max = 10; FxR_min = -FxR_max;

% State & input definition(状態と入力の定義) ( SX: Casadi's symbolic variable(記号変数))
% Vx = SX.sym('Vx'); Beta = SX.sym('Beta'); r = SX.sym('r');   %symシンボリック変数
% states = [Vx;Beta;r]; dim_x = length(states);

% delta = SX.sym('delta'); FxR = SX.sym('FxR');
% controls = [delta;FxR]; dim_u = length(controls);

% g = 9.8;      %重力加速度
% m = 1.98;     %重量
% Iz = 0.0142;    %慣性モーメント
% a = 0.147;     %中心から前輪
% b = 0.107;     %中心から後輪
% L = a+b;      %前輪から後輪
% mu = 0.19;    %摩擦係数
% CaF = 6.50; %前輪タイヤスティフネス
% CaR = 4.62; %後輪タイヤスティフネス
% C_rf = 45;
% r_rear_tire = 0.05;
% FzF = b*m*g/L;%前方荷重
% FzR = a*m*g/L;%後方荷重




%ドリフトのリファレンス状態
% beta_eq = -55.26*pi/180;
% Vx_eq = 0.6;
% r_eq = 1.769;
% delta_eq = -18*pi/180;
% % F_eq = 1.753;
%  F_eq = 1.3;
% % beta_eq = -2.412*pi/180;
% % Vx_eq = 8;
% % r_eq = -0.6369;


% % FyF = mu*FzF;

% %状態方程式の右辺
% rhs = [(controls(2)-(-3.0/(1+exp(-8.4*(atan(states(2)+a*states(3)/states(1))-controls(1))))+1.5)*sin(controls(1)))/m + states(3)*states(1)*states(2);
%     ((-3.0/(1+exp(-8.4*(atan(states(2)+a*states(3)/states(1))-controls(1))))+1.5) + (-2*sqrt(2.1*2.1-controls(2)*controls(2))/(1+exp(-4.34*atan(states(2)-b*states(3)/states(1))))+sqrt(2.1*2.1-controls(2)*controls(2))))/(m*states(1)) - states(3);
%     (a*(-3.0/(1+exp(-8.4*(atan(states(2)+a*states(3)/states(1))-controls(1))))+1.5) - b*(-2*sqrt(2.1*2.1-controls(2)*controls(2))/(1+exp(-4.34*atan(states(2)-b*states(3)/states(1))))+sqrt(2.1*2.1-controls(2)*controls(2))))/Iz];

% %状態方程式の定義
% f = Function('f',{states,controls},{rhs});

% % Input series (U = {u1, u2, ..., uN})入力配列
% U = SX.sym('U',dim_u,N); % Decision variables (controls)

% % P contains Initial State +  Reference, disturbance, etc. 初期状態とリファレンス状態
% P = SX.sym('P',dim_x + dim_x);
% % parameters (which include the initial state and the reference state)

% % N+1 step input状態配列
% X = SX.sym('X',dim_x,(N+1));
% % A vector that represents the states over the optimization problem.最適化問題の状態を表す配列

% obj = 0; % Objective function目的関数
% g = [];  % constraints vector制約ベクトル

% % Q = diag([100,1000,100]);  % weighing matrices (states)
% % R = diag([20,20]); % weighing matrices (controls)
% % S = diag([150,1500,150]); 
% Q = diag([100,100,100]);  % weighing matrices (states)
% R = diag([1,0]); % weighing matrices (controls)
% S = diag([150,150,150]); 

% st  = X(:,1); % initial state初期状態
% g = [g;st-P(1:dim_x)]; % initial condition constraints初期状態制約


% for k = 1:N
%     st = X(:,k);  con = U(:,k);
%     obj = obj+(st-P(dim_x+1:dim_x+dim_x))'*Q*(st-P(dim_x+1:dim_x+dim_x)) + (con-[-18*pi/180;1.753])'*R*(con-[-18*pi/180;1.753]);% calculate objステージコストの計算
% %     obj = obj+(st-P(dim_x+1:dim_x+dim_x))'*Q*(st-P(dim_x+1:dim_x+dim_x)) + (con-[-12*pi/180;433.6])'*R*(con-[-12*pi/180;433.6]);
%     st_next = X(:,k+1);
%     f_value = f(st,con);
%     st_next_euler = st+ (T*f_value); % (st_next_euler - st)/T = f_value
%     g = [g;st_next-st_next_euler]; % compute constraints
% end
% st = X(:,N+1);
% obj = obj + (st-P(dim_x+1:dim_x+dim_x))'*S*(st-P(dim_x+1:dim_x+dim_x));  %終端コスト

% % make the decision variable one column  vector
% OPT_variables = [reshape(X,dim_x*(N+1),1);reshape(U,dim_u*N,1)];  %1列に変換する

% nlp_prob = struct('f', obj, 'x', OPT_variables, 'g', g, 'p', P);   %構造体配列(4つのフィールドを1つにまとめる)

% %IPOPT（Interior Point OPTimizer）の設定値
% opts = struct;
% opts.ipopt.max_iter = 2000;
% opts.ipopt.print_level =0;%0,3
% opts.print_time = 0;
% opts.ipopt.acceptable_tol =1e-8;
% opts.ipopt.acceptable_obj_change_tol = 1e-6;

% %最適化ソルバーの設定(名前、使用するソルバー、最適化する構造体、ソルバーの設定)
% solver = nlpsol('solver', 'ipopt', nlp_prob,opts);

% %最適化問題の制約条件と変数の上下限
% args = struct; % arguments

% args.lbg(1:dim_x*(N+1)) =  -1e-20;  % Equality constraints
% args.ubg(1:dim_x*(N+1)) =  1e-20;   % Equality constraints

% args.lbx(1:dim_x:dim_x*(N+1),1) = 0; %state vx lower bound
% args.ubx(1:dim_x:dim_x*(N+1),1) = 100/3.6; %state vx upper bound
% args.lbx(2:dim_x:dim_x*(N+1),1) = -80*pi/180; %state beta lower bound
% args.ubx(2:dim_x:dim_x*(N+1),1) = 80*pi/180; %state beta upper bound
% args.lbx(3:dim_x:dim_x*(N+1),1) = -5; %state yaw rate lower bound
% args.ubx(3:dim_x:dim_x*(N+1),1) = 5; %state yaw rate upper bound    

% args.lbx(dim_x*(N+1)+1:dim_u:dim_x*(N+1)+dim_u*N,1) = delta_min; %u lower bound
% args.ubx(dim_x*(N+1)+1:dim_u:dim_x*(N+1)+dim_u*N,1) = delta_max; %u upper bound
% args.lbx(dim_x*(N+1)+2:dim_u:dim_x*(N+1)+dim_u*N,1) = 0; %u lower bound
% args.ubx(dim_x*(N+1)+2:dim_u:dim_x*(N+1)+dim_u*N,1) = mu*FzR; %u upper bound



%これより上で1回(50ステップ)の最適計算を定義
%----------------------------------------------
% ALL OF THE ABOVE IS JUST A PROBLEM SET UP


% THE SIMULATION LOOP SHOULD START FROM HERE
%-------------------------------------------
%これより下でシミュレーションをする


%rosノード立ち上げ-------------------------------------------
rosinit('http://192.168.0.103:11311/');
node = robotics.ros.Node('controller');

%poseSub = rossubscriber('/vrpn_client_node/minicar3/pose','geometry_msgs/PoseStamped',@poseCallback);
pub = robotics.ros.Publisher(node,'/control_signal003','std_msgs/Float32MultiArray');
msg = rosmessage(pub);

%--------------------------------------------------------------

%natnetsdk
% create an instance of the natnet client class
fprintf( 'Creating natnet class object\n' )
natnetclient = natnet;

% connect the client to the server (multicast over local loopback) -
% modify for your network
fprintf( 'Connecting to the server\n' )
natnetclient.HostIP = '192.168.0.102';
natnetclient.ClientIP = '192.168.0.101';
natnetclient.ConnectionType = 'Multicast';
natnetclient.connect;
if ( natnetclient.IsConnected == 0 )
    fprintf( 'Client failed to connect\n' )
    fprintf( '\tMake sure the host is connected to the network\n' )
    fprintf( '\tand that the host and client IP addresses are correct\n\n' ) 
    return
end


data_natnet = natnetclient.getFrame; % method to get current frame
pos_x = data_natnet.RigidBodies(1).x;
pos_y = data_natnet.RigidBodies(1).y;
qx = data_natnet.RigidBodies(1).qx;
qy = data_natnet.RigidBodies(1).qy;
qz = data_natnet.RigidBodies(1).qz;
qw = data_natnet.RigidBodies(1).qw;
q = quaternion(qx,qy,qz,qw);
qRot = quaternion(0,0,0,1);
yaw_natnet = make_yaw(q,qRot);
T_natnet_last =  data_natnet.fTimestamp;
iframe0 = data_natnet.iFrame;

vs_old = [0.5*pos_x;0.5*pos_y;yaw_natnet];
vs_first =vs_old;


t0 = 0;
x0 = [0.0; 0*pi/180; 0]; %initial condition初期状態
% xs = [0.6; -55.26*pi/180; 1.769]; %reference posture;リファレンス状態
% xs = [8; -1.195*pi/180; -0.6663];

xx(:,1) = x0;  %xx contains the history of states状態が記憶されている
t(1) = t0;
iframe(1)= iframe0;


% u0 = zeros(N,dim_u);        % predicted control inputs for each robot予測制御入力
% X0 = repmat(x0,1,N+1)'; % initialization of the states decision variables状態決定変数の初期化(x0をN+1個コピー)



sim_tim = 50; % Maximum simulation time最大シミュレーション回数

% Start MPC
count = 0;
% xx1 = [];   % state in the prediction horizon corresponding to the optimal control input最適な制御入力に対応する予測範囲内の状態(状態の保存)
u_cl=[];    %入力の保存

% the main simulaton loop... it works as long as the error is greater
% than 10^-6 and the number of mpc steps is less than its maximum
% value.誤差が 10^-6 より大きく、mpc ステップ数が最大値より小さい限り機能します。
total_sim = 200;%シミュレーション全体の回数(おそらく任意)
% main_loop = tic;
disp('Calculating ...\n');
flag_50 = 0;%半分終えたかの判定


vs = [0;0;0];

%Store state, control inputs
VS = zeros(3,total_sim);

VS(:,1) = vs;


% sat_r = zeros(1,total_sim);
% alphaR = zeros(1,total_sim);
% alphasl_R = zeros(1,total_sim);

toc_1 = [];
toc_2 = [];
toc_3 = [];

total_sim_pre = 100;

%pre入力のパブリッシュ----------------------------------------------------
steer_pwm_cmd = 400;
speed_pwm_cmd = 50;
data_pub = [speed_pwm_cmd,steer_pwm_cmd];
msg.Data = single(data_pub);
send(pub,msg);
%--------------------------------------------------------------------

rate = rosrate(50);
while(count < total_sim_pre)
    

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
    dT_natnet = T_natnet - T_natnet_last;
    t0 = t0 + dT_natnet;
    dT_natnet_all(count+1) = dT_natnet; 
    T_natnet_last = T_natnet;
    iframe0 = data_natnet.iFrame;
    iframe(count+1) = iframe0;
    vs(1) = 0.5*pos_x;
    vs(2) = 0.5*pos_y;
    vs(3) = yaw_natnet;

    %--------------------------------------------------------------------
    % Apply the control and shift the solution
    [x0,vs_old] = vs_calc(vs,vs_old);
    xx(:,count+2) = x0;

    

    
   
    t(count+2) = t0;
    VS(:,count+2) = vs;
    count = count + 1;

    waitfor(rate);
     
end
% tic;

% t_trans = t0 ;
% t_toc3 = toc;

input_mpc_index = 1;

speed_pwm_cmd = 200;
rate = rosrate(100);
while(count < total_sim_pre+total_sim)
    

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
    dT_natnet = T_natnet - T_natnet_last;
    t0 = t0 + dT_natnet;
    dT_natnet_all(count+1) = dT_natnet; 
    T_natnet_last = T_natnet;
    iframe0 = data_natnet.iFrame;
    iframe(count+1) = iframe0;
    vs(1) = 0.5*pos_x;
    vs(2) = 0.5*pos_y;
    vs(3) = yaw_natnet;

    %--------------------------------------------------------------------
    % Apply the control and shift the solution
    [x0,vs_old] = vs_calc(vs,vs_old);
    xx(:,count+2) = x0;

    
    %入力のパブリッシュ----------------------------------------------------
    steer = input_mpc(input_mpc_index,1) * 180/ pi;
    steer_pwm_cmd = 0.0155738863665622 * steer^3 - 0.0486958509672695 * steer^2 + 18.1629833664192 * steer ;
    %speed_pwm_cmd = u(1,2)*200;
    data_pub = [speed_pwm_cmd,steer_pwm_cmd];
    msg.Data = single(data_pub);
    send(pub,msg);
    %--------------------------------------------------------------------

    input_mpc_index =input_mpc_index + 1;
   
    t(count+2) = t0;
    VS(:,count+2) = vs;
    count = count + 1;

    waitfor(rate);
     
end

 % steer = input_mpc(input_mpc_index,1) * 180/ pi;
 %    steer_pwm_cmd = 0.0155738863665622 * steer^3 - 0.0486958509672695 * steer^2 + 18.1629833664192 * steer ;
 %    %speed_pwm_cmd = u(1,2)*200;
    data_pub = [0,0];
    msg.Data = single(data_pub);
    send(pub,msg);
% while(count < total_sim+total_sim_pre)

%     t_toc1 = toc;
%     toc_1  =[toc_1;t_toc1-t_toc3];

%     args.p = [x0;xs]; % set the values of the parameters vector初期状態とリファレンス状態
%     % initial value of the optimization variables
%     args.x0  = [reshape(X0',dim_x*(N+1),1);reshape(u0',dim_u*N,1)];          %状態と入力の初期状態
%     sol = solver('x0', args.x0, 'lbx', args.lbx, 'ubx', args.ubx,...
%         'lbg', args.lbg, 'ubg', args.ubg,'p',args.p);                        %最適化問題を解く

%     t_toc2 = toc;
%     toc_2  =[toc_2;t_toc2-t_toc1];

%     u = reshape(full(sol.x(dim_x*(N+1)+1:end))',dim_u,N)';                   % get controls only from the solution最適問題より得た制御入力の配列を取り出す
%     xx1(:,1:dim_x,count+1)= reshape(full(sol.x(1:dim_x*(N+1)))',dim_x,N+1)'; % get solution TRAJECTORY最適問題より得た状態系列を取り出す
%     u_cl= [u_cl ; u(1,:)];

%     %入力のパブリッシュ----------------------------------------------------
%     steer = u(1,1)* 180/ pi;
%     steer_pwm_cmd = 0.0155738863665622 * steer^3 - 0.0486958509672695 * steer^2 + 18.1629833664192 * steer ;
%     speed_pwm_cmd = u(1,2)*200;
%     data_pub = [speed_pwm_cmd,steer_pwm_cmd];
%     msg.Data = single(data_pub);
%     send(pub,msg);
%     %--------------------------------------------------------------------
   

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
%     dT_natnet = T_natnet - T_natnet_last;
%     t0 = t0 + dT_natnet;
%     dT_natnet_all(count+1) = dT_natnet; 
%     T_natnet_last = T_natnet;
%     iframe0 = data_natnet.iFrame;
%     iframe(count+1) = iframe0;
%     vs(1) = 0.5*pos_x;
%     vs(2) = 0.5*pos_y;
%     vs(3) = yaw_natnet;
    

%     %--------------------------------------------------------------------
%     % Apply the control and shift the solution
%     [x0,vs_old] = vs_calc(vs,vs_old);
%     xx(:,count+2) = x0;

%     X0 = reshape(full(sol.x(1:dim_x*(N+1)))',dim_x,N+1)'; % get solution TRAJECTORY
%     % Shift trajectory to initialize the next step
%     X0 = [X0(2:end,:);X0(end,:)];

%     if (count > total_sim/2 && flag_50 ==0)
%         flag_50 = 1;
%         disp('Calculating ... 50%');
%     end

%    t(count+2) = t0;
   

%    VS(:,count+2) = vs;
%    count = count + 1;
   
%    t_toc3 = toc;
%    toc_3  =[toc_3;t_toc3-t_toc2];
%    rate = rosrate(50);
     
% end
% main_loop_time = toc(main_loop);
% ss_error = norm((x0-xs),2);
% average_mpc_time = main_loop_time/(count+1)

figure(100);
subplot(3,1,1)
plot(xx(1,1:end-1),'k','Linewidth',2);hold on;
subplot(3,1,2)
plot(xx(2,1:end-1)*180/pi,'k','Linewidth',2);hold on;
subplot(3,1,3)
plot(xx(3,1:end-1),'k','Linewidth',2);hold on;


%%figure
% figure(100);
% subplot(3,1,1)
% stairs(t,xx(1,1:end-1),'k','Linewidth',2);hold on;
% plot(t,ones(total_sim, 1)*Vx_eq,':r','Linewidth',1.5);
% xlabel('time(s)');
% ylabel('V_x(m/s)');
% legend('V_x','V_x^{eq}')
% hold on
% subplot(3,1,2)
% stairs(t,xx(2,1:end-1)*180/pi,'k','Linewidth',2);hold on;
% plot(t,ones(total_sim, 1)*beta_eq*180/pi,':r','Linewidth',1.5);
% xlabel('time(s)');
% ylabel('��(degree)');
% legend('��','��^{eq}')
% hold on 
% subplot(3,1,3)
% stairs(t,xx(3,1:end-1),'k','Linewidth',2);hold on;
% plot(t,ones(total_sim, 1)*r_eq,':r','Linewidth',1.5);
% xlabel('time(s)');
% ylabel('yaw rate(rad/s)');
% legend('r','r^{eq}')


% figure(101);
% subplot(2,1,1)
% plot(t,u_cl(:,1)*180/pi,'b');
% xlabel('time(s)');
% ylabel('delta(degree)');
% subplot(2,1,2)
% plot(t,u_cl(:,2),'b');
% xlabel('time(s)');
% ylabel('F_{xR}(N)');
% grid on

% figure(110);
% plot(t,alphaR(2:end)*180/pi,'b');hold on;
% plot(t,alphasl_R(2:end)*180/pi,'r');
% xlabel('time(s)')
% ylabel('��_R(degree)')
% legend('alphaR','alphaR_{sl}')

% %% Visualize the trajectory

% player(VS(1,:), VS(2,:), a, b, VS(3,:), u_cl(:,1),  sat_r, t, ones(total_sim, 1)*beta_eq*180/pi, xx(2,1:end-1)*180/pi, ones(total_sim, 1)*delta_eq*180/pi, xx(3,1:end-1)*180/pi, ones(total_sim, 1)*F_eq, u_cl(:,2))
rosshutdown;