clear all3............................................................................................................................................................................................................................
close all
clc

% CasADi v3.5.5
addpath('C:/casadi_matlab')
import casadi.*

% COMSで共有メモリを使う場合は        use_shmem=1,SIM_SET=0
% 単にシミュレーションをするだけなら   use_shmem=0,SIM_SET=1
use_shmem = 0;
SIM_SET = 1;
 % 0:'for coms', 1:'for kbm'

if use_shmem == 1
    % C library for a shared memory
    %%addpath('C:\Users\TatsuyaIshiguro\source\repos\test_sharedmemory_c\test_sharedmemory_c')
    % import
    % unloadlibrary test_sharedmemory_c

    %%loadlibrary('optdata_shared_memory', 'test_sharedmemory_c.h','addheader','diff_coms_sensor');
    % loadlibrary('optdata_shared_memory', 'diff_coms_sensor.h','addheader','test_sharedmemory_c');

    %%calllib('optdata_shared_memory', 'OpenSharedMemory');
    %%ref_data = calllib('optdata_shared_memory', 'GetSharedMemoryObject_RefData');
    %%initial_state_input = calllib('optdata_shared_memory', 'GetSharedMemoryObject_OptData');
NET.addAssembly(cd + "/DataPacket.dll");
NET.addAssembly(cd + "/Class2.dll");
shmComs2Mat = RTCLib.COMSToMatlab;
shmMat2Coms = SubLib.MatlabToCOMS;

% read data 
%%shmComs2Mat.Open("COMS_OBSERVATION", "OBS_MUTEX");
%%shmMat2Coms.Open("COMS_CONTROL", "CONT_MUTEX");
shmComs2Mat.Open("COMS_OBSERVATION", "COMS_OBSERVATION_MUTEX");
shmMat2Coms.Open("COMS_CONTROL_INPUT", "COMS_CONTROL_INPUT_MUTEX");

% initial read
shmMat2Coms.Read();
shmComs2Mat.Read();
%   dataToCOMS = shmMat2Coms.Get();
%                  dataToMat = shmComs2Mat.Get();
%  tmp = dataToCOMS;
%                 ref_data.Value.flag_update_opt = 1;
%                 tmp.tireAngle = 0;
%                 tmp.velocity = 0;
%                 ref_data.Value.flag_control_start = 1;
%  

% get local data
% dataToCOMS = shmMat2Coms.Get();
% dataToMat = shmComs2Mat.Get();

%デバック用
% for i=1:1000
%     tmp = dataToCOMS;
%     tmp.N = i;
%     tmp.count = i;
%     tmp.tireAngle = 0.01;
%     tmp.velocity = 1.5;
% 
%     shmMat2Coms.Set(tmp);
%     shmMat2Coms.Write();
% 
%     log and so on
%     pause(0.1);
% end





%     ref_data.Value
%     initial_state_input.Value
    % 初期化
    
%     initial_state_input.Value.px0 = 0.0;
%     initial_state_input.Value.py0 = 0.0;
%     initial_state_input.Value.v0 = 0.0;
%     initial_state_input.Value.theta0 = 0.0;
%     initial_state_input.Value.delta0 = 0.0;
%     initial_state_input.Value.delta_ref0 = 0.0;
%     initial_state_input.Value.v_ref0 = 0.0;
%     ref_data.Value.ref_v = 0.0;
%     ref_data.Value.ref_delta = 0.0;
%     ref_data.Value.flag_update_opt = 0;
%     ref_data.Value.flag_update_control = 0;
%     ref_data.Value.flag_control_start = 0;
% 
%     ref_data.Value
%     initial_state_input.Value
end

vehicle_model = 2; % 2:シミュレーション用 3:一次遅れ系
% 1:set hard constraint for parking spot, 0:not set 
% １の場合は終端状態が目標状態をとるためのハード制約を加える
add_terminal_constraint = 0; 

% パラメータ設定
T = 0.2; % 制御周期
N = 20; % 予測ステップ
SIM_TIME = 20; % シミュレーション時間
% 評価関数の重み
% 2ステップ以降の姿勢[x,y,v,θ,δ]にかける重み
Q1 = 0.05*diag([10,10,1,20,1]);
% 1ステップ後の姿勢[x,y,v,θ,δ]にかける重み
Q2 = 2*diag([200,200,5,200,5]);
% SVMの正則化項にかける重み
Q3=1e-4;
% 入力[dδ,dv]にかける重み
R = 2*diag([10,10]);

% 1:直線の方程式 2:直線からの距離 3:SVM(計算間隔補完無) 4:SVM(計算間隔補完有)
avoid_mode = 4;
min_mode = 0; % 0:not use min, 1:use min
obstacle_mode = 0; % 0:static 1:dynamic

%% 凸多角形障害物
% 頂点の位置
% vertex = [x1a y1a; ... ; xna yna; x1b y1b; ... ; xnb ynb; ... ];
% 様々な形状
vertex = [
    7 3; 6 4; 4 4.5; 2.5 3; 3 1; 4 0; 6 -0.2; 7 1;
    21 2; 19 6; 14 8; 11 9; 9 4; 9 -2; 16 -2;
    16 9; 13 11
    ];
% vertex = [
%     7 1; 6 2; 4 2.5; 2.5 1; 3 -1; 4 -2; 6 -2.2; 7 -1;
%     ];
% 並列駐車
% vertex = [
%     0 -1; 0 -5; 4.3 -5; 4.3 -1; 
%     5.7 -1; 5.7 -5; 10 -5; 10 -1;
%     4.3 -4; 4.3 -5; 5.7 -5; 5.7 -4;
%     0 3; 0 2; 10 2; 10 3;
%     ];
% 線分
% vertex = [
%     2 4; 9 -3; 
%     7 -10; 15 -1;
%     12 6; 20 -2
%     ];
% vertex = [
%     5 4; 5 -3; 
%     10 -10; 10 -1;
%     15 6; 15 -2
%     ];
% 頂点の数
vertex_num = [8; 7; 2];
% vertex_num = [8];
% vertex_num = [4; 4; 4; 4]; % 並列駐車
% vertex_num = [2; 2; 2]; % 線分
% 障害物の数
poly_num = length(vertex_num);
% 直線の式の係数計算
if avoid_mode == 1
    poly_alpha = [];
    poly_beta = [];
    poly_gamma = [];
    index = 0;
    for i = 1:poly_num
        poly_alpha = [poly_alpha; vertex(index+vertex_num(i),2)-vertex(index+1,2)];
        poly_beta = [poly_beta; vertex(index+1,1)-vertex(index+vertex_num(i),1)];
        poly_gamma = [poly_gamma;
            vertex(index+vertex_num(i),1)*vertex(index+1,2)-vertex(index+1,1)*vertex(index+vertex_num(i),2)];
        index = index+1;
        for j = 1:vertex_num(i)-1
            poly_alpha = [poly_alpha; vertex(index,2)-vertex(index+1,2)];
            poly_beta = [poly_beta; vertex(index+1,1)-vertex(index,1)];
            poly_gamma = [poly_gamma; vertex(index,1)*vertex(index+1,2)-vertex(index+1,1)*vertex(index,2)];
            index = index+1;
        end 
    end
elseif avoid_mode == 2
    index = 0;
    poly_alpha = [];
    poly_beta = [];
    poly_gamma = [];
    for i = 1:poly_num
        alpha = vertex(index+vertex_num(i),2)-vertex(index+1,2);
        beta = vertex(index+1,1)-vertex(index+vertex_num(i),1);
        gamma = vertex(index+vertex_num(i),1)*vertex(index+1,2)...
            -vertex(index+1,1)*vertex(index+vertex_num(i),2);
        d = sqrt(alpha*alpha+beta*beta);
        poly_alpha = [poly_alpha; alpha/d];
        poly_beta = [poly_beta; beta/d];
        poly_gamma = [poly_gamma; gamma/d];
        index = index+1;
        for j = 1:vertex_num(i)-1
            alpha = vertex(index,2)-vertex(index+1,2);
            beta = vertex(index+1,1)-vertex(index,1);
            gamma = vertex(index,1)*vertex(index+1,2)...
            -vertex(index+1,1)*vertex(index,2);
            d = sqrt(alpha*alpha+beta*beta);
            poly_alpha = [poly_alpha; alpha/d];
            poly_beta = [poly_beta; beta/d];
            poly_gamma = [poly_gamma; gamma/d];
            index = index+1;
        end 
    end
end

%% 円形障害物
obs_r = [];
% 円の中心と半径
% circle = [x1 y1 r1; x2 y2 r2; ... ]
circle = [4 2 2; 10 0 2; 16 2 2; 22 0 2; 4 8 2; 10 6 2; 16 8 2; 22 6 2];
circle_num = 0;
obs_num = poly_num+circle_num;
% 初期位置を変えるときに使う
tmp_x = [];
tmp_y = [];
for i = 1:51
    for j = 1:6
        tmp_x = [tmp_x; 0.0 + 0.2*(i-1)];
        tmp_y = [tmp_y; 0.0 + 0.2*(j-1)];
    end
end

NumLoop = 1; % シミュレーションの反復回数
NumShape = 1; % 基本１
xxx = zeros(5,SIM_TIME/T+1,NumLoop);    % 各時刻における状態
xxx1 = zeros(N+1,5,SIM_TIME/T,NumLoop); % 各時刻における予測状態（予測経路）
time_per_loop_array = zeros(SIM_TIME/T,NumLoop);
time_per_loop_array_suc = [];           % SIM_TIME/T × num_success
peak_time_array = zeros(NumLoop,1);
peak_time_array_suc = [];               % num_success × 1
average_time_array = zeros(NumLoop,1);
average_time_array_suc = [];            % num_success × 1
finish_time_array = zeros(NumLoop,1);
total_time_array = zeros(NumLoop,1);
constrants_array = zeros(NumLoop,1);
variables_array = zeros(NumLoop,1);
ave = zeros(NumLoop,NumShape);
pea = zeros(NumLoop,NumShape);
con = zeros(NumLoop,NumShape);
var = zeros(NumLoop,NumShape);

% 探索解を調べる際は，NumLoop,num_iterationを変更し，
% 最初のx0設定もループで変わらないように変更する
% mpc内の初期値設定のコメントアウトをはずして，
% mpcで使うwhile文を while(count < 1) にする．
flog = zeros(NumLoop, 1);
xlog = zeros(NumLoop, N+1);
ylog = zeros(NumLoop, N+1);
thetalog = zeros(NumLoop, N+1);
iter = [];

kbm_log = zeros(NumLoop, 5*N); % per iteration
num_collision = 0;
num_localsol = 0;
num_opt_failed = 0;
cs_opt_failure = [];

% 駐車成功，失敗時の初期位置を格納する配列
x0_suc = [];
y0_suc = [];
x0_fai = [];
y0_fai = [];
x0_all = [];
y0_all = [];

l_car = 2.395; % 車両長さ 2.395
w_car = 1.095; % 車両幅  1.095
lf = 1.53; % ホイールベース 1.53
overhang = (l_car-lf)/2;
margin = 0.1; %10^-3;
iteration_num = 10000; % 最適化反復上限 10^4
total_sim = SIM_TIME / T;

% 目標姿勢 [x; y; v; θ; δ]
x_goal = [20; 10; 0; 0; 0]; % scenario 1
% x_goal = [20; 0; 0; 0; 0];
% x_goal = [25; 10; 0; 0; 0]; % scenario 2
% x_goal = [5; -3.1; 0; pi/2; 0]; % parking
dim_x_goal = length(x_goal);

for obs_mode = 1:NumShape
    for n_cal = 1:NumLoop
        collision_chk_flag = 0; % 1:collision , 0:no collision
        localsol_chk_flag = 1; % 1:complete the task 0:local optimal solution
        % 初期位置 [x; y; v; θ; δ]
        x0 = [10; 0; 0; 0; 0];
        dim_x0 = length(x0);
        % 初期入力 [dδ; dv]
        u_start = [0; 0];
        dim_u_start = length(u_start);
        
        % 初期位置の更新
        tmpx0 = tmp_x(n_cal);
        tmpy0 = tmp_y(n_cal);
        x0(1) = tmpx0;
        x0(2) = tmpy0;

        % State & input definition ( SX: Casadi's symbolic variable)
        x = SX.sym('x');
        y = SX.sym('y');
        v = SX.sym('v');
        theta = SX.sym('theta');
        delta = SX.sym('delta');
        states = [x; y; v; theta; delta]; 
        dim_x = length(states); %5次元
        
        delta_dot= SX.sym('delta_dot'); 
        v_dot = SX.sym('v_dot');
        controls = [delta_dot; v_dot]; 
        dim_u = length(controls);
        
        % Nonlinear bicycle model (error system x = [ye, yedot, theta_e, theta_e dot,steer, vel])
        % states = [x, y, v, theta, delta, delta_dot]
        % controls = [delta_dot, v_dot]
        % rhs = [x_dot, y_dot, v_dot, theta_dot,　delta_dot]
        
        if vehicle_model == 2
            rhs = [
                states(3)*cos(states(4));
                states(3)*sin(states(4));
                controls(2);                        % y_dot
                states(3)/lf*tan(states(5));
                controls(1)                         % theta_2dot
                ]; 
        elseif vehicle_model == 3
            K_v = 0.6;
            K_delta = 0.6;
            T_v = 0.2;        
            T_delta = 0.2;
            rhs = [
                states(3)*cos(states(4));
                states(3)*sin(states(4));
                (K_v*controls(2)-states(3))/T_v;
                states(3)/lf*tan(states(5));
                (K_delta*controls(1)-states(5))/T_delta     % theta_2dot
                ]; 
        end

        % f = f(x,u,t). Linear case: f(x,u) = Ax+Bu
        f = Function('f',{states,controls},{rhs}); % nonlinear mapping function f(x,u)

        % Input series (U = {u1, u2, ..., uN})
        U = SX.sym('U',dim_u,N); % Decision variables (controls)

        % P contains Initial State +  Reference, disturbance, etc. 
        if length(obs_r) == 0 || obstacle_mode == 0  %obs_r 円形障害物の半径，obs_c 円形障害物の中心の座標
            P = SX.sym('P',dim_x0 + dim_x_goal + dim_u_start);
        elseif length(obs_r) >= 1 && obstacle_mode == 1
            P = SX.sym('P',dim_x0 + dim_x_goal + dim_u_start + 2); % 最後の2は動的円形障害物の座標分
        end

        % N+1 step input
        X = SX.sym('X',dim_x,(N+1)); %縦にxの次元，横にN＋１

        if avoid_mode == 3
            a = SX.sym('a', obs_num, N+1);
            b = SX.sym('b', obs_num, N+1);
            c = SX.sym('c', obs_num, N+1);
        elseif avoid_mode == 4
            a = SX.sym('a', obs_num, N);
            b = SX.sym('b', obs_num, N);
            c = SX.sym('c', obs_num, N);
        end

        obj = 0; % Objective function
        
        % 不等式，等式制約は配列 g に全部入れる
        g = [];  % constraints vector

        st  = X(:,1); % initial state
        g = [g;st-P(1:dim_x0)]; % initial condition constraints                                 
        
        %% 評価関数の定義と車両モデルの制約定義
        st = X(:,1);  con2 = U(:,1); % 初期入力と初期状態？
        st_next = X(:,2);
        f_value = f(st,con2);
        st_next_euler = st + (T*f_value);

        obj = obj + (st - P(dim_x0+1:dim_x0+dim_x_goal))' * Q1 * (st - P(dim_x0+1:dim_x0+dim_x_goal));
%終端コストφ？
        g = [g; con2 - P(dim_x0+dim_x_goal+1:dim_x0+dim_x_goal+dim_u_start)];   
       
        len_g_kbm1 = length(g);
        g = [g; st_next-st_next_euler];
        for k = 2:N
            st = X(:, k);
            con2 = U(:, k);    
            con1 = U(:, k-1); 
            if vehicle_model == 2
                obj = obj + (con2 - con1)' * R * (con2 - con1);
            elseif vehicle_model == 3 
                obj = obj + (con2-con1)' * R * (con2-con1);
            end
            
            obj = obj + (st - P(dim_x0+1:dim_x0+dim_x_goal))'*Q1*(st - P(dim_x0+1:dim_x0+dim_x_goal));

            st_next = X(:, k+1);
            f_value = f(st, con2);
            st_next_euler = st + (T * f_value); % (st_next_euler - st)/T = f_value 離散化
            
            g = [g; st_next-st_next_euler]; % compute constraints  
            
            if k == N
                len_g_kbm2 = length(g);
%                 st_terminal = X(:, k+2);
%                 g = [g; st_terminal - st_next];
                % g = [g; st_next(3)];
                num_terminal_cons = 0; %length(st);
            end
            
            len_g1 = length(g);
        end

        st = X(:, N+1);
        con2 = U(:, N);
      
        par_obj = 0;
        obj = obj + (st - P(dim_x0+1:dim_x0+dim_x_goal))' * Q2 * (st - P(dim_x0+1:dim_x0+dim_x_goal)) ;
        if avoid_mode == 3
            for i = 1:obs_num                
                for j = 1:N+1
                     obj = obj +Q3*(a(i,j)*a(i,j)+b(i,j)*b(i,j));
                end    
            end
        elseif avoid_mode == 4
            for i = 1:obs_num                
                for j = 1:N
                     obj = obj +Q3*(a(i,j)*a(i,j)+b(i,j)*b(i,j));
                end    
            end
        end
      
         %  obj = obj + S*max(0,1)^2;
       
        
        %% 駐車スポットに入るためのハード制約
        if add_terminal_constraint == 1
            st = X(:,end);
            [x_car, y_car] = get_rec_vertex(st, l_car, w_car, vehicle_model);
            g = [g;x_car;y_car];
            cmp_dim_x_goal = 8;
        elseif add_terminal_constraint == 0
            cmp_dim_x_goal = 0;
        end
        %% 衝突回避制約定義
        constraint_num = 0; % 制約の数
        if avoid_mode == 1 % 直線の方程式
            n_start = length(g);
            for j = 1:N+1            
                st = X(:, j);
                [x_car, y_car] = get_rec_vertex(st, l_car+margin, w_car+margin, vehicle_model);
                alpha_car = y_car(end)-y_car(1); 
                beta_car = x_car(1)-x_car(end);
                gamma_car = x_car(end)*y_car(1)-x_car(1)*y_car(end);
                for k = 1:length(x_car)-1
                    alpha_car = [alpha_car; y_car(k)-y_car(k+1)]; 
                    beta_car = [beta_car; x_car(k+1)-x_car(k)];
                    gamma_car = [gamma_car; x_car(k)*y_car(k+1)-x_car(k+1)*y_car(k)];
                end 
                for i = 1:circle_num % 円
                    [x_car_r1, y_car_r1] = ...
                        get_rec_vertex(st, l_car+2*circle(i,3)+margin, w_car+margin, vehicle_model);
                    [x_car_r2, y_car_r2] = ...
                        get_rec_vertex(st, l_car+margin, w_car+2*circle(i,3)+margin, vehicle_model);
                    x_car_r = [x_car_r1(1);x_car_r1(2);x_car_r2(2);x_car_r2(3);
                        x_car_r1(3);x_car_r1(4);x_car_r2(4);x_car_r2(1)
                    ];
                    y_car_r = [y_car_r1(1);y_car_r1(2);y_car_r2(2);y_car_r2(3);
                        y_car_r1(3);y_car_r1(4);y_car_r2(4);y_car_r2(1)
                    ];
                    distance = (y_car_r(end)-y_car_r(1))*circle(i,1)+(x_car_r(1)-x_car_r(end))*circle(i,2)+...
                        x_car_r(end)*y_car_r(1)-x_car_r(1)*y_car_r(end); 
                    for k = 1:length(x_car_r)-1
                        distance = [distance; 
                            (y_car_r(k)-y_car_r(k+1))*circle(i,1)+(x_car_r(k+1)-x_car_r(k))*circle(i,2)+...
                            x_car_r(k)*y_car_r(k+1)-x_car_r(k+1)*y_car_r(k)];
                    end 
                    g = [g; -min(distance)];
                    for k = 1:length(x_car)
                        g = [g; (circle(i,1)-x_car(k))*(circle(i,1)-x_car(k))+...
                            (circle(i,2)-y_car(k))*(circle(i,2)-y_car(k))-circle(i,3)*circle(i,3)   
                        ];
                    end
                end
                index = 0;
                for i = 1:poly_num
                    if vertex_num(i) == 2 % 線分の交差判定
                        distance = [ 
                            (poly_alpha(index+1)*x_car(end)+poly_beta(index+1)*y_car(end)+poly_gamma(index+1))*...
                            (poly_alpha(index+1)*x_car(1)+poly_beta(index+1)*y_car(1)+poly_gamma(index+1));
                            (alpha_car(1)*vertex(index+1,1)+beta_car(1)*vertex(index+1,2)+gamma_car(1))*...
                            (alpha_car(1)*vertex(index+2,1)+beta_car(1)*vertex(index+2,1)+gamma_car(1))
                        ];
                        g = [g; max(distance)]; 
                        for l = 1:length(x_car)-1
                            distance = [ 
                                (poly_alpha(index+1)*x_car(l)+poly_beta(index+1)*y_car(l)+poly_gamma(index+1))*...
                                (poly_alpha(index+1)*x_car(l+1)+poly_beta(index+1)*y_car(l+1)+poly_gamma(index+1));
                                (alpha_car(l+1)*vertex(index+1,1)+beta_car(l+1)*vertex(index+1,2)+gamma_car(l+1))*...
                                (alpha_car(l+1)*vertex(index+2,1)+beta_car(l+1)*vertex(index+2,1)+gamma_car(l+1))
                                ];
                            g = [g; max(distance)]; 
                        end
                    else
                        for l = 1:length(x_car)
                            distance = [];
                            for k = 1:vertex_num(i)
                                distance = [distance; 
                                    poly_alpha(index+k)*x_car(l)+poly_beta(index+k)*y_car(l)+poly_gamma(index+k)];
                            end
                            g = [g; -min(distance)]; 
                        end
                        for l = 1:vertex_num(i)
                            distance = [];
                            for k = 1:length(x_car)
                                distance = [distance; 
                                    alpha_car(k)*vertex(index+l,1)+beta_car(k)*vertex(index+l,2)+gamma_car(k)];
                            end
                            g = [g; -min(distance)]; 
                        end
                    end
                    index = index+vertex_num(i);
                end    
            end
            n_end = length(g);
            constraint_num = n_end - n_start;
        elseif avoid_mode == 2 % 直線からの距離
            n_start = length(g);
            for j = 1:N+1            
                st = X(:, j);
                [x_car, y_car] = get_rec_vertex(st, l_car+margin, w_car+margin, vehicle_model);
                alpha_car = y_car(end)-y_car(1);
                beta_car = x_car(1)-x_car(end); 
                gamma_car = x_car(end)*y_car(1)-x_car(1)*y_car(end);
                car_line_d = sqrt(alpha_car*alpha_car+beta_car*beta_car);
                for k = 1:length(x_car)-1
                    alpha = y_car(k)-y_car(k+1);
                    beta = x_car(k+1)-x_car(k); 
                    gamma = x_car(k)*y_car(k+1)-x_car(k+1)*y_car(k);
                    d = sqrt(alpha*alpha+beta*beta);
                    alpha_car = [alpha_car; alpha];
                    beta_car = [beta_car; beta];
                    gamma_car = [gamma_car; gamma];
                    car_line_d = [car_line_d; d];
                end 
                for i = 1:circle_num % 円
                    [x_car_r1, y_car_r1] = ...
                        get_rec_vertex(st, l_car+2*circle(i,3)+margin, w_car+margin, vehicle_model);
                    [x_car_r2, y_car_r2] = ...
                        get_rec_vertex(st, l_car+margin, w_car+2*circle(i,3)+margin, vehicle_model);
                    x_car_r = [x_car_r1(1);x_car_r1(2);x_car_r2(2);x_car_r2(3);
                        x_car_r1(3);x_car_r1(4);x_car_r2(4);x_car_r2(1)
                    ];
                    y_car_r = [y_car_r1(1);y_car_r1(2);y_car_r2(2);y_car_r2(3);
                        y_car_r1(3);y_car_r1(4);y_car_r2(4);y_car_r2(1)
                    ];
                    distance = (y_car_r(end)-y_car_r(1))*circle(i,1)+(x_car_r(1)-x_car_r(end))*circle(i,2)+...
                        x_car_r(end)*y_car_r(1)-x_car_r(1)*y_car_r(end); 
                    for k = 1:length(x_car_r)-1
                        distance = [distance; 
                            (y_car_r(k)-y_car_r(k+1))*circle(i,1)+(x_car_r(k+1)-x_car_r(k))*circle(i,2)+...
                            x_car_r(k)*y_car_r(k+1)-x_car_r(k+1)*y_car_r(k)];
                    end 
                    g = [g; -min(distance)];
                    for k = 1:length(x_car)
                        g = [g; (circle(i,1)-x_car(k))*(circle(i,1)-x_car(k))+...
                            (circle(i,2)-y_car(k))*(circle(i,2)-y_car(k))-circle(i,3)*circle(i,3)   
                        ];
                    end
                end
                index = 0;
                for i = 1:poly_num
                    if vertex_num(i) == 2 % 線分の交差判定
                        distance = [ 
                            (poly_alpha(index+1)*x_car(end)+poly_beta(index+1)*y_car(end)+poly_gamma(index+1))*...
                            (poly_alpha(index+1)*x_car(1)+poly_beta(index+1)*y_car(1)+poly_gamma(index+1));
                            (alpha_car(1)*vertex(index+1,1)+beta_car(1)*vertex(index+1,2)+gamma_car(1))*...
                            (alpha_car(1)*vertex(index+2,1)+beta_car(1)*vertex(index+2,1)+gamma_car(1))
                        ];
                        g = [g; max(distance)]; 
                        for l=1:length(x_car)-1
                            distance = [ 
                            (poly_alpha(index+1)*x_car(l)+poly_beta(index+1)*y_car(l)+poly_gamma(index+1))*...
                            (poly_alpha(index+1)*x_car(l+1)+poly_beta(index+1)*y_car(l+1)+poly_gamma(index+1));
                            (alpha_car(l+1)*vertex(index+1,1)+beta_car(l+1)*vertex(index+1,2)+gamma_car(l+1))*...
                            (alpha_car(l+1)*vertex(index+2,1)+beta_car(l+1)*vertex(index+2,1)+gamma_car(l+1))
                            ];
                            g = [g; max(distance)]; 
                        end
                        index = index+2;
                        continue
                    end
                    for l = 1:length(x_car)
                        distance = [];
                        for k=1:vertex_num(i)
                            distance = [distance; 
                                poly_alpha(index+k)*x_car(l)+poly_beta(index+k)*y_car(l)+poly_gamma(index+k)];
                        end
                        g = [g; -min(distance)]; 
                    end
                    for l = 1:vertex_num(i)
                        distance = [];
                        for k=1:length(x_car)
                            distance = [distance; 
                    (alpha_car(k)*vertex(index+l,1)+beta_car(k)*vertex(index+l,2)+gamma_car(k))/car_line_d(k)];
                        end
                        g = [g; -min(distance)]; 
                    end
                    index = index+vertex_num(i);
                end    
            end
            n_end = length(g);
            constraint_num = n_end - n_start;
        elseif avoid_mode == 3 % SVM(計算間隔補完無)
            n_start = length(g);
            for j = 1:N+1
                st = X(:, j);
                [x_car, y_car] = get_rec_vertex(st, l_car+margin, w_car+margin, vehicle_model);
                index = 0;
                for i = 1:poly_num
                    for k = 1:length(x_car)
                        g = [g; -a(i,j)*x_car(k)-b(i,j)*y_car(k)-c(i,j)];
                    end
			        for k = 1:vertex_num(i)
                        g = [g; a(i,j)*vertex(index+k,1)+b(i,j)*vertex(index+k,2)+c(i,j)];
                    end
                    index = index+vertex_num(i);
                end    
                for i = 1:circle_num % 円
                    [x_car_r1, y_car_r1] = ...
                        get_rec_vertex(st, l_car+2*circle(i,3)+margin, w_car+margin, vehicle_model);
                    [x_car_r2, y_car_r2] = ...
                        get_rec_vertex(st, l_car+margin, w_car+2*circle(i,3)+margin, vehicle_model);
                    x_car_r = [x_car_r1; x_car_r2];
                    y_car_r = [y_car_r1; y_car_r2];
                    l = poly_num + i;
                    for k = 1:length(x_car_r)
                        g = [g; -a(l,j)*x_car_r(k)-b(l,j)*y_car_r(k)-c(l,j)];
                    end
                    g = [g; a(l,j)*circle(i,1)+b(l,j)*circle(i,2)+c(l,j)];
                    for k = 1:length(x_car)
                        g = [g; (circle(i,1)-x_car(k))*(circle(i,1)-x_car(k))+...
                            (circle(i,2)-y_car(k))*(circle(i,2)-y_car(k))-circle(i,3)*circle(i,3)   
                        ];
                    end
                end
            end
            n_end = length(g);
            constraint_num = n_end - n_start; % 制約の数
        elseif avoid_mode == 4 % SVM(計算間隔補完有)
            n_start = length(g);
            for j = 1:N
                st = X(:, j);
                st_after = X(:, j+1);
                [x_car, y_car] = get_rec_vertex(st, l_car+margin, w_car+margin, vehicle_model);
                [x_car_after, y_car_after] = ...
                    get_rec_vertex(st_after, l_car+margin, w_car+margin, vehicle_model);
                x_car = [x_car; x_car_after];
                y_car = [y_car; y_car_after];
                index = 0;
                for i = 1:poly_num   
                    for k=1:length(x_car)
                        g = [g; -x_car(k)*a(i,j)-y_car(k)*b(i,j)-c(i,j)];
                    end
			        for k = 1:vertex_num(i)
                        g = [g; a(i,j)*vertex(index+k,1)+b(i,j)*vertex(index+k,2)+c(i,j)];
                    end           
                    index = index+vertex_num(i);
                end    
                for i = 1:circle_num % 円
                    [x_car_r1, y_car_r1] = ...
                        get_rec_vertex(st, l_car+2*circle(i,3)+margin, w_car+margin, vehicle_model);
                    [x_car_r2, y_car_r2] = ...
                        get_rec_vertex(st, l_car+margin, w_car+2*circle(i,3)+margin, vehicle_model);
                    [x_car_r3, y_car_r3] = ...
                        get_rec_vertex(st_after, l_car+2*circle(i,3)+margin, w_car+margin, vehicle_model);
                    [x_car_r4, y_car_r4] = ...
                        get_rec_vertex(st_after, l_car+margin, w_car+2*circle(i,3)+margin, vehicle_model);
                    x_car_r = [x_car_r1; x_car_r2; x_car_r3; x_car_r4];
                    y_car_r = [y_car_r1; y_car_r2; y_car_r3; y_car_r4];
                    l = poly_num + i;
                    for k = 1:length(x_car_r)
                        g = [g; -a(l,j)*x_car_r(k)-b(l,j)*y_car_r(k)-c(l,j)];
                    end
                    g = [g; a(l,j)*circle(i,1)+b(l,j)*circle(i,2)+c(l,j)];
                    for k = 1:length(x_car)
                        g = [g; (circle(i,1)-x_car(k))*(circle(i,1)-x_car(k))+...
                            (circle(i,2)-y_car(k))*(circle(i,2)-y_car(k))-circle(i,3)*circle(i,3)   
                        ];
                    end
                end
            end
            n_end = length(g);
            constraint_num = n_end - n_start; % 制約の数
        end

        %% nlp定義
        if avoid_mode == 3
		    OPT_variables = [
                reshape(X,dim_x*(N+1),1);
                reshape(U,dim_u*N,1);
				reshape(a, obs_num*(N+1), 1);
                reshape(b, obs_num*(N+1), 1);
                reshape(c, obs_num*(N+1), 1)
                ];  
	    elseif avoid_mode == 4
		    OPT_variables = [
                reshape(X, dim_x*(N+1), 1);
                reshape(U, dim_u*N, 1);
                reshape(a, obs_num*N, 1);
                reshape(b, obs_num*N, 1);
                reshape(c, obs_num*N, 1)
                ];        
	    else
            OPT_variables = [reshape(X,dim_x*(N+1),1);reshape(U,dim_u*N,1)];
        end
        num_variables = length(OPT_variables);

        % reshape(OBS_d,num_obs*2*(N+1),1)
%         nlp = struct('x', beta, 'f', 0, 'g', constraint);
        nlp_prob = struct('f', obj, 'x', OPT_variables, 'g', g, 'p', P); % ここからのxはstatesじゃなくてOPT_variables
        
        %% オプション設定
         % opts = struct;
         % opts.snopt.major_iter = iteration_num;
         % opts.snopt.print_level = 3;%0,3
         % opts.snopt.output_file = 'snopt_log.txt';
         % opts.print_time = 0;
       opts = struct;
       opts.ipopt.max_iter = iteration_num;
       opts.ipopt.print_level = 3;%0,3
       opts.ipopt.output_file = 'ipopt_log.txt';
       opts.print_time = 0;
% %        opts.qpsol_options.error_on_fail = false;
% % opts = struct('qpsol', 'qpoases');
% % opts.qpsol_options.error_on_fail = false;
% options = struct;
% options.print_file = 'snopt_output.txt';
%        opts = struct;
%          opts.bonmin.max_iter = num_iteration;
%          opts.bonmin.print_level = 3;%0,3
%          opts.print_time = 0;
%         opts.ipopt.tol = 1e-3;
%         opts.ipopt.acceptable_tol = 1e-6;
%         opts.ipopt.acceptable_constr_viol_tol = 1e-6;
%         opts.ipopt.acceptable_obj_change_tol = 1e-6;
%         opts.ipopt.fixed_variable_treatment = 'make_constraint';
%         opts.ipopt.mu_init = 1e-3;
%         if obs_shape(2) == 1 || obs_shape(5) == 1
%             opts.ipopt.mu_init = 1e-6;
%         end
%         opts.ipopt.mu_linear_decrease_factor = 0.1;
%         opts.ipopt.mu_target = 1e-3;
%         opts.ipopt.alpha_for_y = 'max';
%         opts.ipopt.kappa_d = 1; % obtain local minimum
%         opts.ipopt.fast_step_computation = 'yes'; % obtain local minimum
%         opts.ipopt.mu_strategy = 'adaptive'; % for farkas
%         opts.ipopt.mu_max_fact = 0.01;
%         opts.ipopt.warm_start_init_point = 'yes'; % for farkas
%         opts.ipopt.output_file = 'result.txt';
%         opts.file_print_level = 8;

%% ソルバー設定
% IP-based solver
        solver = nlpsol('solver', 'ipopt', nlp_prob, opts);
%           solver = nlpsol('solver', 'sqpmethod', nlp_prob, opts);
%         
         % log_content = fileread('snopt_log.txt');
         log_content = fileread('ipopt_log.txt');

         iteration_lines = strfind(log_content, 'iter');
         iteration_counts = sscanf(log_content(iteration_lines+5:iteration_lines+15), '%d');

% 結果をファイルに保存
fileID = fopen('iteration_counts.txt', 'w');
fprintf(fileID, '%d\n', iteration_counts);
fclose(fileID);
       
%             solver = nlpsol('solver', 'snopt', nlp_prob, options);
%            solver = integrator('solver', 'snopt', nlp_prob, opts);
             % solver = nlpsol('solver', 'snopt', nlp_prob, opts);



% SQP-based solver
%         solver = nlpsol('solver', 'sqpmethod', nlp_prob, struct('qpsol', 'qpoases')); % active-set method
%         solver = nlpsol('solver', 'sqpmethod', nlp_prob, struct('qpsol', 'osqp')); % Operator Splitting Quadratic Program

%        ↓は使わない
%         solver = nlpsol('solver', 'scpgen', nlp_prob, struct('qpsol',
%         'nlp'));  % active-set method using MX variables 
%         solver = nlpsol('solver', 'sqpmethod', nlp_prob, struct('qpsol', 'qrqp')); % active-set method

%% 制約の上下限定義
        args = struct; % arguments

        % constraint(g)に関する制約
        % ()内は1からdim_x+(N+1)までの要素に関してという意味。つまり今回は全部。
        % lower bound/upper bound ともに0なので等式制約

        dim_g = length(g);
        args.lbg(1:1*(dim_x+dim_u+num_terminal_cons)+par_obj+N*dim_x,1) = 0;  % -1e-20  % Equality constraints
        args.ubg(1:1*(dim_x+dim_u+num_terminal_cons)+par_obj+N*dim_x,1) = 0;  %  1e-20  % Equality constraints
        if add_terminal_constraint == 1
            args.lbg(1*(dim_x+dim_u+num_terminal_cons)+par_obj+N*dim_x+1:...
                1*(dim_x+dim_u+num_terminal_cons+cmp_dim_x_goal/2)+par_obj+N*dim_x,1) = 4;  % -1e-20  % Equality constraints
            args.ubg(1*(dim_x+dim_u+num_terminal_cons)+par_obj+N*dim_x+1:...
                1*(dim_x+dim_u+num_terminal_cons+cmp_dim_x_goal/2)+par_obj+N*dim_x,1) = 6;  %  1e-20  % Equality constraints
            args.lbg(1*(dim_x+dim_u+num_terminal_cons+cmp_dim_x_goal)+par_obj+N*dim_x+1:...
                1*(dim_x+dim_u+num_terminal_cons+cmp_dim_x_goal)+par_obj+N*dim_x,1) = -4;  % -1e-20  % Equality constraints
            args.ubg(1*(dim_x+dim_u+num_terminal_cons+cmp_dim_x_goal)+par_obj+N*dim_x+1:...
                1*(dim_x+dim_u+num_terminal_cons+cmp_dim_x_goal)+par_obj+N*dim_x,1) = -1;  %  1e-20  % Equality constraints
        end
        if avoid_mode < 3
            args.lbg(1*(dim_x+dim_u+num_terminal_cons+cmp_dim_x_goal)+par_obj+N*dim_x+1:...
                1*(dim_x+dim_u+num_terminal_cons+cmp_dim_x_goal)+par_obj+N*dim_x+constraint_num,1) = 0; % 1e-6
            args.ubg(1*(dim_x+dim_u+num_terminal_cons+cmp_dim_x_goal)+par_obj+N*dim_x+1:...
                1*(dim_x+dim_u+num_terminal_cons+cmp_dim_x_goal)+par_obj+N*dim_x+constraint_num,1) = inf;
        else
            args.lbg(1*(dim_x+dim_u+num_terminal_cons+cmp_dim_x_goal)+par_obj+N*dim_x+1:...
                1*(dim_x+dim_u+num_terminal_cons+cmp_dim_x_goal)+par_obj+N*dim_x+constraint_num,1) = 1e-6; 
            args.ubg(1*(dim_x+dim_u+num_terminal_cons+cmp_dim_x_goal)+par_obj+N*dim_x+1:...
                1*(dim_x+dim_u+num_terminal_cons+cmp_dim_x_goal)+par_obj+N*dim_x+constraint_num,1) = inf;
        end
        % 1*(dim_x+dim_u)+N*dim_x
        % 1*(dim_x+dim_u)+N*dim_x+num_obs*(N+1)
        % 1*(dim_x+dim_u)+N*dim_x+num_obs*(N+1)*2
        % length(g)
        % OPT_variables(states,control)に関する制約
        % 不等式制約。すべての実数値をとる場合はinf, -infを書かないとエラー
        % (1:dim_x:dim_x*(N+1),1):1番目のインデックスからdin_x個おきにdim_x*(N+1)まで適用
        % states = [x, y, v,  theta, delta, delta_dot]
        % states = [1, 2, 3,  4,     5,     6,       ]
        % controls = [theta_2dot, v_dot]

        v_lim = [-3; 0]; % [lower; upper]
        delta_dot_max = 2*pi;%pi*35/180; %
        delta_dot_min = -delta_dot_max;
        v_dot_max = 1;  %2
        v_dot_min = -v_dot_max;

        args.lbx(1:dim_x:dim_x*(N+1),1) = -inf;                %state x         lower bound
        args.ubx(1:dim_x:dim_x*(N+1),1) =  inf;                %state x         upper bound
        args.lbx(2:dim_x:dim_x*(N+1),1) = -inf;                %state x_dot     lower bound
        args.ubx(2:dim_x:dim_x*(N+1),1) =  inf;                %state x_dot     upper bound
        args.lbx(3:dim_x:dim_x*(N+1),1) =  -2;          %state v         lower bound
        args.ubx(3:dim_x:dim_x*(N+1),1) =   2;          %state v         upper bound
        args.lbx(4:dim_x:dim_x*(N+1),1) =  -inf;                %state y_dot     lower bound
        args.ubx(4:dim_x:dim_x*(N+1),1) =  inf;                %state y_dot     upper bound
        args.lbx(5:dim_x:dim_x*(N+1),1) = -40*pi/180;   %-35      %state theta     lower bound
        args.ubx(5:dim_x:dim_x*(N+1),1) =  40*pi/180;   %35     %state theta     upper bound

        % OPT_variablesの入力の項はdim_x*(N+1)(=予測ホライズン分のstates)+1から最後まで
        if vehicle_model == 2
            args.lbx(dim_x*(N+1)+1:dim_u:dim_x*(N+1)+dim_u*N,1) = delta_dot_min; % delta steer lower bound
            args.ubx(dim_x*(N+1)+1:dim_u:dim_x*(N+1)+dim_u*N,1) = delta_dot_max; % delta steer upper bound
            args.lbx(dim_x*(N+1)+2:dim_u:dim_x*(N+1)+dim_u*N,1) = v_dot_min; % accel lower bound
            args.ubx(dim_x*(N+1)+2:dim_u:dim_x*(N+1)+dim_u*N,1) = v_dot_max; % accel upper bound
        elseif vehicle_model == 3
            args.lbx(dim_x*(N+1)+1:dim_u:dim_x*(N+1)+dim_u*N,1) = -50*pi/180/K_delta; % delta steer lower bound
            args.ubx(dim_x*(N+1)+1:dim_u:dim_x*(N+1)+dim_u*N,1) = 50*pi/180/K_delta; % delta steer upper bound
            args.lbx(dim_x*(N+1)+2:dim_u:dim_x*(N+1)+dim_u*N,1) = -5/3.6/K_v; % accel lower bound
            args.ubx(dim_x*(N+1)+2:dim_u:dim_x*(N+1)+dim_u*N,1) = 5/3.6/K_v; % accel upper bound
        end
        if avoid_mode == 3 
            args.lbx(dim_x*(N+1)+dim_u*N+1:dim_x*(N+1)+dim_u*N+3*obs_num*(N+1),1) = -inf; % line coefficient lower bound
            args.ubx(dim_x*(N+1)+dim_u*N+1:dim_x*(N+1)+dim_u*N+3*obs_num*(N+1),1) = inf;  % line coefficient lower bound
	    elseif avoid_mode == 4 
            args.lbx(dim_x*(N+1)+dim_u*N+1:dim_x*(N+1)+dim_u*N+3*obs_num*N,1) = -inf; % line coefficient lower bound
            args.ubx(dim_x*(N+1)+dim_u*N+1:dim_x*(N+1)+dim_u*N+3*obs_num*N,1) = inf;  % line coefficient lower bound
        end

%% シミュレーション
        %----------------------------------------------
        % ALL OF THE ABOVE IS JUST A PROBLEM SET UP


        % THE SIMULATION LOOP SHOULD START FROM HERE
        %-------------------------------------------
        % states = [x, x_dot, y, y_dot, theta, theta_dot]
        % states = [1, 2,     3, 4,     5,     6,       ]
        % controls = [theta_2dot, v_dot]
        t0 = 0;

        v_P = [x0; x_goal; u_start];
        x_start = x0;
        
        if length(obs_r) >= 1 && obstacle_mode == 1
            v_P = [v_P; obs_c(1); obs_c(2)];
        end
        xx = [];
        xx(:,1) = x0; % xx contains the history of states
        
        if SIM_SET == 0
            % COMS用
             shmComs2Mat.Read();
             sense = shmComs2Mat.Get();
            temp_px        = sense.globalX;
            temp_py        = sense.globalY;
            temp_v         = sense.velocity;
            temp_theta     = sense.globalYaw;
            temp_delta     = sense.tireAngle;
            temp_count     = sense.step;
            temp_delta_ref = 0;
            temp_v_ref     = 0;

            temp_x0 = [temp_px; temp_py; temp_v; temp_theta; temp_delta];
            temp_u0 = [temp_delta_ref; temp_v_ref];
% 
%             disp(sense);
%             disp(temp_x0);
%             disp(temp_u0);

            v_P(1:dim_x0) = temp_x0;
            v_P(dim_x0+dim_x_goal+1:dim_x0+dim_x_goal+dim_u_start) = temp_u0;

%             disp(v_P);

            xx(:,1) = temp_x0;
%             temp_px        = initial_state_input.Value.px0;
%             temp_py        = initial_state_input.Value.py0;
%             temp_v         = initial_state_input.Value.v0;
%             temp_theta     = initial_state_input.Value.theta0;
%             temp_delta     = initial_state_input.Value.delta0;
%             temp_delta_ref = initial_state_input.Value.delta_ref0;
%             temp_v_ref     = initial_state_input.Value.v_ref0;
% 
%             temp_x0 = [temp_px; temp_py; temp_v; temp_theta; temp_delta];
%             temp_u0 = [temp_delta_ref; temp_v_ref];
% 
%             v_P(1:dim_x0) = temp_x0;
%             v_P(dim_x0+dim_x_goal+1:dim_x0+dim_x_goal+dim_u_start) = temp_u0;
% 
%             xx(:,1) = temp_x0;
        end
        t = zeros(SIM_TIME/T,1);
        t(1) = t0;

        u0 = zeros(N,dim_u);    % N ×　dim_u    % predicted control inputs for each robot
        if SIM_SET == 0
            X0 = repmat(temp_x0,1,N+1)';
        elseif SIM_SET == 1
            X0 = repmat(x0,1,N+1)'; % dim_x × N+1   % initialization of the states decision variables
        end
        if avoid_mode == 3
            a0 = ones(obs_num, N+1);
            b0 = ones(obs_num, N+1);
		    c0 = ones(obs_num, N+1);
	    elseif avoid_mode == 4 
            a0 = ones(obs_num, N);
            b0 = ones(obs_num, N);
		    c0 = ones(obs_num, N);
        end

        % Start MPC
        count = 0;
        xx1 = [];   % state in the prediction horizon corresponding to the optimal control input
        u_cl= []; 
        ucl2= [];
        Output2= [];


        % the main simulaton loop... it works as long as the error is greater
        % than 10^-6 and the number of mpc steps is less than its maximum
        % value.
        main_loop = tic;
        disp('Calculating ...\n');
        flag_50 = 0;
        time_per_loop = zeros(total_sim,1);
        
        array_projected_pos_car = zeros(2*N/T,1);
        
%% シミュレーション実行
        while(count < total_sim)
            %% 初期値セット
            args.p = v_P; % set the values of the parameters vector
            % initial value of the optimization variables
            args.x0  = [reshape(X0',dim_x*(N+1),1); reshape(u0',dim_u*N,1)];
            if avoid_mode == 3 
                a0 = [a0(obs_num+1:end,:);a0(end-obs_num+1:end,:)];
                b0 = [b0(obs_num+1:end,:);b0(end-obs_num+1:end,:)];
                c0 = [c0(obs_num+1:end,:);c0(end-obs_num+1:end,:)];
                args.x0 = [
                    args.x0;
                    reshape(a0', obs_num*(N+1), 1);
                    reshape(b0', obs_num*(N+1), 1);
                    reshape(c0', obs_num*(N+1), 1)
                    ];
            elseif avoid_mode == 4 
                a0 = [a0(obs_num+1:end,:);a0(end-obs_num+1:end,:)];
                b0 = [b0(obs_num+1:end,:);b0(end-obs_num+1:end,:)];
                c0 = [c0(obs_num+1:end,:);c0(end-obs_num+1:end,:)];
                args.x0 = [
                    args.x0;
                    reshape(a0', obs_num*N, 1);
                    reshape(b0', obs_num*N, 1);
                    reshape(c0', obs_num*N, 1)
                    ];
            end
        %      reshape(obs_d0',dim_obs*(N+1),1)
        
              [x0_x, x0_y] = get_rec_vertex1(x0, l_car+margin, w_car+margin, vehicle_model);
        
%         A = [obs_x1(1), obs_y1(1); obs_x1(2), obs_y1(2); obs_x1(3), obs_y1(3); obs_x1(4), obs_y1(4); obs_x1(5), obs_y1(5); obs_x1(6), obs_y1(6); obs_x1(7), obs_y1(7); obs_x1(8), obs_y1(8)];

%  xm = x0_x;
%  ym = x0_y;
%   C = [0.005, 0.005, 0.005, 0.005, 0.005, 0.005, 0.005, 0.005];
% % xm = st_x(1,1);
% % ym = st_y(1,1);
% [XM,YM] = meshgrid(xm, ym);
% Z = zeros(size(XM));
% 
%  
% for i = 1:numel(xm)
%     for j = 1:numel(ym)
%         for k = 1:8
%             Z(i,j) = Z(i,j) + 1/(((XM(i,j) - A(k, 1))^2 + (YM(i,j) - A(k, 2))^2) + C(k));
%         end
%     end
% end
% obj = obj + Z(1,1)+ Z(2,2)+ Z(3,3)+ Z(4,4);
%  nlp_prob = struct('f', obj, 'x', OPT_variables, 'g', g, 'p', P);
%          solver = nlpsol('solver', 'ipopt', nlp_prob, opts);
            %% 最適化と時間計測
            if n_cal==1 && count==0
                % なぜか1回目だけ時間が長くなるため，仮の最適化をここで行う
                tic;
                tmp_sol = solver('x0', args.x0, 'lbx', args.lbx, 'ubx', args.ubx,...
                    'lbg', args.lbg, 'ubg', args.ubg,'p',args.p);
                toc;
            end
            each_loop = tic;
            sol = solver('x0', args.x0, 'lbx', args.lbx, 'ubx', args.ubx, ...
                'lbg', args.lbg, 'ubg', args.ubg,'p',args.p);
            time_per_loop(count+1) = toc(each_loop)*1000;
            t(count+1) = t0;
            %% 次の最適化初期値設定
            u = reshape(full(sol.x(dim_x*(N+1)+1:dim_x*(N+1)+dim_u*N))',dim_u,N)' ;% get controls only from the solution
            xx1(:,1:dim_x,count+1) = reshape(full(sol.x(1:dim_x*(N+1)))',dim_x,N+1)'; % get solution TRAJECTORY
                u_cl= [u_cl ; u(1,:)];
                ucl2= [ucl2 ; u(2,:)];
                
            % Apply the control and shift the solution
            [t0, x0, u0] = shift(T, t0, x0, u, f)
            
            if SIM_SET == 0
                % COMSから初期状態，入力を入れる
              %  ref_data.Value
              % initial_state_input.Value
              shmComs2Mat.Read();
              sense = shmComs2Mat.Get();
%               disp(sense);
            temp_px        = sense.globalX;
            temp_py        = sense.globalY;
            temp_v         = sense.velocity;
            temp_theta     = sense.globalYaw;
            temp_delta     = sense.tireAngle;
            temp_count     = sense.step;
            temp_delta_ref = 0.0;
            temp_v_ref     = 0.0;
            temp_x0 = [temp_px; temp_py; temp_v; temp_theta; temp_delta];
            temp_u0 = [temp_delta_ref; temp_v_ref];
% % %             CSVFileName = 'test2.csv';

            Output = [temp_px, temp_py,temp_v,temp_theta,temp_delta,temp_count];
            Output2 = [Output2 ; Output];
%             C_ = [{'Gender','Age','Smoker','BloodPressure1','BloodPressure2'};Output2];
% vertcat(C_{1:6,:})
% % %             writematrix(Output2,CSVFileName)
            label = {'globalX' 'globalY' 'velocity' 'globalYaw' 'tireAngle' 'step'};
% data1 = (0:10)'; 
% data2 = (0:10)';
% data3 = (0:10)';
% data4 = (0:10)';
% data5 = (0:2:20)';
% data1(1) = NaN;
% data1(2) = NaN;
% data2(4) = Na
% table 型のデータ T に変換
Q = array2table(Output2);
ud = array2table(ucl2);
Q.Properties.VariableNames = label; % 各行ラベルを代入
%table データ内の数値データを cell 配列に変換
Q.label1 = num2cell(Q.globalX);
Q.label2 = num2cell(Q.globalY);
Q.label3 = num2cell(Q.velocity);
Q.label4 = num2cell(Q.globalYaw);
Q.label5 = num2cell(Q.tireAngle);
Q.label6 = num2cell(Q.step);

writetable(Q,'ReadDate.csv','Delimiter',',','QuoteStrings',true)
writetable(ud,'inputData.csv','Delimiter',',','QuoteStrings',true)

            
             


%                 temp_px        = initial_state_input.Value.px0;
%                 temp_py        = initial_state_input.Value.py0;
%                 temp_v         = initial_state_input.Value.v0;
%                 temp_theta     = initial_state_input.Value.theta0;
%                 temp_delta     = initial_state_input.Value.delta0;
%                 temp_delta_ref = initial_state_input.Value.delta_ref0;
%                 temp_v_ref     = initial_state_input.Value.v_ref0;
%                 temp_x0 = [temp_px; temp_py; temp_v; temp_theta; temp_delta];
%                 temp_u0 = [temp_delta_ref; temp_v_ref];
                
                v_P(1:dim_x0) = temp_x0;
                v_P(dim_x0+dim_x_goal+1:dim_x0+dim_x_goal+dim_u_start) = temp_u0;
                
                xx(:,count+2) = temp_x0;

%                 disp(v_P);
%                 disp(xx);

            elseif SIM_SET == 1
                % 通常のシミュレーションの場合はこっち
                v_P(1:dim_x0) = x0;
                v_P(dim_x0+dim_x_goal+1:dim_x0+dim_x_goal+dim_u_start) = u(2, :);
                xx(:,count+2) = x0;
% 
%                 disp(v_P);
%                 disp(xx);

            end
            
            X0 = reshape(full(sol.x(1:dim_x*(N+1)))',dim_x,N+1)'; % get solution TRAJECTORY
            % Shift trajectory to initialize the next step
            X0 = [X0(2:end,:);X0(end,:)];   % 次の予測ステップは現在のホライズンの2ステップ目。次ホライズンの最後のステップは現在の最終ステップと同じものをいれておく。
%             X0 = repmat(temp_x0,1,N+1)';

             % 探索軌跡確認シミュレーション用 使わないときはコメントアウト
%             v_P = [x_start; x_goal; u_start];
%             X0 = repmat(x0,1,N+1)';

            if length(obs_r) >=1 && obstacle_mode == 1
                v_P(dim_x0+dim_x_goal+dim_u_start+1) = v_P(dim_x0+dim_x_goal+dim_u_start+1) + v_obs*T*cos(v_theta);
                v_P(dim_x0+dim_x_goal+dim_u_start+2) = v_P(dim_x0+dim_x_goal+dim_u_start+2) + v_obs*T*sin(v_theta);
            end
            
            %% Projected C-space上の障害物の点の軌跡
%             if obs_shape(1) == 1
%             obs_x = obs_x1(64);
%             obs_y = obs_y1(64);
%             array_projected_pos(2*(count+1)-1:2*(count+1)) = get_projected_pos_reccar(xx(:,count+1), obs_x, obs_y, l_car, w_car, lf, vehicle_model);        
%             else
%             obs_x = obs_x1(16);
%             obs_y = obs_y1(16);
% %             obs_x = obs_x1(1);
% %             obs_y = obs_y1;
%             array_projected_pos(2*(count+1)-1:2*(count+1)) = get_projected_pos_reccar(xx(:,count+1), obs_x, obs_y, l_car, w_car, lf, vehicle_model);        
%             end

            %% 最適性判定
            if localsol_chk_flag == 1
                planed_state = reshape(full(sol.x(1:dim_x*(N+1)))',dim_x,N+1)';
                st = planed_state(1, :);  
                if (st(1)-x_goal(1))^2+(st(2)-x_goal(2))^2<=0.01 && (st(4)-x_goal(4))^2 <= (pi/18)^2
                    localsol_chk_flag = 0; 
                    finish_time_array(n_cal) = T*count;
                end
            end

            %% 出力ログ
            if (count > total_sim/2 && flag_50 ==0)
                flag_50 = 1;
                disp('Calculating ... 50%');
            end
            count = count + 1;
            kbm_log(n_cal,:) = full(sol.g(len_g_kbm1+1:len_g_kbm2));
            if avoid_mode == 3 
                a0 = full(sol.x(dim_x*(N+1)+dim_u*N+1:dim_x*(N+1)+dim_u*N+obs_num*(N+1)));
                b0 = full(sol.x(dim_x*(N+1)+dim_u*N+obs_num*(N+1)+1:dim_x*(N+1)+dim_u*N+2*obs_num*(N+1)));
                c0 = full(sol.x(dim_x*(N+1)+dim_u*N+2*obs_num*(N+1)+1:dim_x*(N+1)+dim_u*N+3*obs_num*(N+1)));
		    elseif avoid_mode == 4 
                a0 = full(sol.x(dim_x*(N+1)+dim_u*N+1:dim_x*(N+1)+dim_u*N+obs_num*N));
                b0 = full(sol.x(dim_x*(N+1)+dim_u*N+obs_num*N+1:dim_x*(N+1)+dim_u*N+2*obs_num*N));
			    c0 = full(sol.x(dim_x*(N+1)+dim_u*N+2*obs_num*N+1:dim_x*(N+1)+dim_u*N+3*obs_num*N));
            end
            sol.f
            flog(n_cal) = double(full(sol.f));
            xlog(n_cal,:) = xx1(1:end,1)';
            ylog(n_cal,:) = xx1(1:end,2)';
            thetalog(n_cal,:) = xx1(1:end,4)';

            %% 最適性出力
            opt_status = solver.stats;
            opt_flag = strcmp(solver.stats.return_status, 'Solve_Succeeded')...
                ||strcmp(solver.stats.return_status, 'Solved_To_Acceptable_Level');
            if opt_flag == false
                disp('Solve_Failed')
                cs_opt_failure = [cs_opt_failure; string(solver.stats.return_status)];
                break
            % elseif opt_flag == true
                % disp('Solve_Succeeded')
            end

            %% COMSへの算出結果送信

         if use_shmem == 1
                 dataToCOMS = shmMat2Coms.Get();
                 dataToMat = shmComs2Mat.Get();
                tmp = dataToCOMS;
                ref_data.Value.flag_update_opt = 1;
                tmp.tireAngle = ucl2(count,1);
                tmp.velocity = ucl2(count,2);
%                 tmp.x_goal = x_goal(1);
%                 tmp.y_goal = x_goal(2);
%                 tmp.p_trajx = xx1(2:end,1,count);
%                 tmp.p_trajy = xx1(2:end,2,count);
% %                 trajx = xx1(:,1,1);
%                 trajy = xx1(:,2,1);
              
%                 disp(tmp.p_trajx);
%                 tmp.p_trajx = 5;
%                 tmp.p_trajy = xxx1(:,2,count);

                ref_data.Value.flag_control_start = 1;
%                 disp(u);
 

%                 ref_data.Value.flag_update_opt = 1;
%                 ref_data.Value.arr_delta = u(2:end,1)';
%                 ref_data.Value.arr_v = u(2:end,2)';
%                 ref_data.Value.flag_control_start = 1;
                % 共有メモリへの書き込み


%                 tmp.globalX = xx(1,count+1);
%                 tmp.globalY = xx(2,count+1);
%                 tmp.globalYaw = xx(4,count+1);
                tmp.N=1*count;
                 tmp.count=count;
%           
         

    shmMat2Coms.Set(tmp);
    shmMat2Coms.Write();
         else 
% NET.addAssembly(cd + "/DataPacket.dll");
% shmComs2Mat = RTCLib.COMSToMatlab;
% shmMat2Coms = RTCLib.MatlabToCOMS;
% 
% % read data 
% shmComs2Mat.Open("COMS_OBSERVATION", "OBS_MUTEX");
% shmMat2Coms.Open("COMS_CONTROL", "CONT_MUTEX");
% 
% % initial read
% shmMat2Coms.Read();
% shmComs2Mat.Read();
% 
%               dataToCOMS = shmMat2Coms.Get();
%                  dataToMat = shmComs2Mat.Get();
%                 tmp = dataToCOMS;
%                 disp(xx);
             
              

%                 p.Value.p1 = xx(1,count+1);
%                 p.Value.p2 = xx(2,count+1);
%                 p.Value.p3 = xx(4,count+1);

              
              
               end

            
            
        end
        main_loop_time = toc(main_loop);
        average_mpc_time = main_loop_time/(count+1);
        n_cal
        if opt_flag == false
            disp('Fail in optimization');
        elseif localsol_chk_flag == 1
            disp('Local solution');
        elseif collision_chk_flag == 1
            disp('Collide with obstacles');
        else
            disp('Complete parking task');
        end
        xxx(:,1:count+1,n_cal) = xx;
        xxx1(:,:,1:count,n_cal) = xx1;
        time_per_loop_array(:,n_cal) = time_per_loop;
        peak_time_array(n_cal) = max(time_per_loop(1:end,1));
        average_time_array(n_cal) = average_mpc_time * 1000; % [ms]
        
        %% 初期座標の分類
        if localsol_chk_flag == 0 && collision_chk_flag == 0 && opt_flag == true
            time_per_loop_array_suc = [time_per_loop_array_suc, time_per_loop];
            peak_time_array_suc = [peak_time_array_suc; max(time_per_loop(1:end,1))];
            average_time_array_suc = [average_time_array_suc; average_mpc_time * 1000];
            
            x0_suc = [x0_suc; tmpx0];
            y0_suc = [y0_suc; tmpy0];
        else
            x0_fai = [x0_fai; tmpx0];
            y0_fai = [y0_fai; tmpy0];
        end
        x0_all = [x0_all; tmpx0];
        y0_all = [y0_all; tmpy0];

        constrants_array(n_cal) = dim_g;
        variables_array(n_cal) = num_variables;
        
        iter = [iter; n_cal];
        
        if opt_flag == false
            num_opt_failed = num_opt_failed + 1;
            collision_chk_flag = 0;
            localsol_chk_flag = 0;
        end
        num_collision = num_collision + collision_chk_flag;
        num_localsol = num_localsol + localsol_chk_flag;
        
        t = zeros(SIM_TIME/T,1);
        for i = 1:SIM_TIME/T
            t(i) = T*i;
        end
    end
    ave(:, obs_mode) = average_time_array;
    pea(:, obs_mode) = peak_time_array;
    con(:, obs_mode) = constrants_array;
    var(:, obs_mode) = variables_array;
    
end
if use_shmem == 1
    % 共有メモリ書き込み
    ref_data.Value.flag_control_start = 0;
    p.Value.flag_loop = 0;
end

%% display distance
% figure(123)
% plot(t(1:end),dis_array(1:end-1,1))
% grid on
% hold on
% % ylim([0 0.5])
% xlabel(strcat('simulation time', str_t, ' [s]'))
% ylabel('dinstance [m]')
% % text_distance = text(20,0.2,{'distance',strcat(num2str(dis_array(1)),' m')});
% text_distance_2 = text(20,2.75,{'distance',strcat(num2str(dis_array(1)),' m')});
% hold off

%% グラフの描画
%  figure(100);
%  hold on
%  plot(t,xx(1,1:end-1) , '--r','Linewidth',2);
%  plot(t,xx(2,1:end-1) , ':k','Linewidth',2);
%  plot(t,xx(3,1:end-1) , ':b','Linewidth',2);
%  plot(t,xx(4,1:end-1) , 'c','Linewidth',2);
%  plot(t,xx(5,1:end-1) , ':m','Linewidth',2);
%  xlabel('t [s]')
% legend('x','y','v','theta','delta');
%  grid on
 
figure(200)
plot(iter,flog,'r');
xlabel('number of iteration')
ylabel('objective function value')
grid on
hold off

figure(415)
num_success = NumLoop - num_collision - num_localsol - num_opt_failed;
X = categorical({'Collision','Local Solution','Opt Failed','Success'});
X = reordercats(X,{'Collision','Local Solution','Opt Failed','Success'});
Y = [num_collision num_localsol num_opt_failed num_success];
bar(X,Y)
hold off
% figure(415)
% plot([0 1], [num_failure, num_success])
% hold on
 
 figure(400)
 ref_state = repmat([x_goal(1) x_goal(2) x_goal(4)],NumLoop,1);
 plot(iter,ref_state,'--k');
 hold on
 plot(iter,xlog(:,end),'r');
 hold on
 plot(iter,ylog(:,end),'b');
 hold on
 plot(iter,thetalog(:,end),'g');
 hold on
 xlabel('number of iteration')
 ylabel('vehicle state')
 grid on
 hold off

figure(498)
plot(iter,kbm_log', 'r')
xlabel('number of iteration')
ylabel('kinematic constraint')
grid on
hold off
 
 figure(108)
plot([1:NumLoop], peak_time_array, 'ro' ,'Linewidth',3);
grid on
ylabel('peak time [ms]')
grid on
hold off

figure(109)
plot([1:NumLoop], average_time_array, 'ro' ,'Linewidth',3);
grid on
ylabel('average time [ms]')
grid on
hold off

figure(110)
for i = 1:NumLoop
    plot(t(1:end),time_per_loop_array(:,i))
    ylim([0,500])
    grid on
    hold on
end
xlabel('simulation time [s]')
ylabel('calculation time [ms]')
hold off

% figure(111)
% plot([1:num_success],mindis,'ro' ,'Linewidth',3);
% grid on
% hold on
% ylabel('minimum distance [m]')

 figure(208)
plot([1:num_success], peak_time_array_suc(1:num_success), 'ro' ,'Linewidth',3);
grid on
ylabel('peak time (only success)[ms]')
grid on
hold off

figure(209)
plot([1:num_success], average_time_array_suc(1:num_success), 'ro' ,'Linewidth',3);
grid on
ylabel('average time (only success)[ms]')
grid on
hold off

figure(210)
for i = 1:num_success
    plot(t(1:end),time_per_loop_array_suc(:,i))
    grid on
    hold on
end
xlabel('simulation time [s]')
ylabel('calculation time (only success)[ms]')
hold off

figure(308)
h1 = histogram(peak_time_array_suc,'Normalization','probability','BinWidth',10);
xlabel('worst-case time (only success)[ms]')
ylabel('probability')
hold off

figure(309)
h2 = histogram(average_time_array_suc,'Normalization','probability','BinWidth',10);
xlabel('average CPU time (only success)[ms]')
ylabel('probability')
    

% figure(111)
plot([1:NumLoop], constrants_array, 'ro','Linewidth',3);
grid on
ylabel('number of constraint')
grid on

% figure(112)
plot([1:NumLoop], variables_array, 'ro','Linewidth',3);
grid on
ylabel('number of variable')
grid on

 ref_state = zeros(NumLoop,3);
 ref_state(1:NumLoop) = x_goal(1);
 ref_state(NumLoop+1:NumLoop*2) = x_goal(2);
 ref_state(NumLoop*2+1:NumLoop*3) = x_goal(4);
 
 
% figure(100);
% hold on
% stairs(t,xx(1,1:end-1) , '--r','Linewidth',2);
% stairs(t,xx(2,1:end-1) , '-b','Linewidth',2);
% stairs(t,xx(3,1:end-1) , ':k','Linewidth',2);
% stairs(t,xx(4,1:end-1) , ':.g','Linewidth',2);
% stairs(t,xx(5,1:end-1) , 'c','Linewidth',2);
% stairs(t,xx(6,1:end-1) , 'm','Linewidth',2);
% legend('y_e','y_e_dot','\theta_e','\theta_dot','delta','velocity');
% grid on


% figure(101)
% stairs(t,u_cl);
set(0,'DefaultTextInterpreter','latex')
str_t = ' $t$';
str_u = ' $u$';
str_delta_dot = ' $\dot{\delta}$';
str_v_dot = ' $\dot{v}$';

% set(str1,'Interpreter','tex');
% set(str2,'Interpreter','tex');
% set(str3,'Interpreter','tex');
% set(str4,'Interpreter','tex');

% xlabel(strcat('simulation time ', str_t, ' [s]'))
% ylabel(strcat('control input ', str_u))
% grid on
% L = legend(str_delta_dot, str_v_dot);
% set(L, 'Interpreter', 'latex')
hold off

%% state, input and calculation time
figure(130)
delete(gca)
str_x = ' $x$';
str_y = ' $y$';
str_v = ' $v$';
str_theta = ' $\theta$';
str_delta = ' $\delta$';
subplot(4,4,[1 2])
hold on
plot(t,xx(1,1:end-1) , 'r','Linewidth',1);
plot(t,xx(2,1:end-1) , 'b','Linewidth',1);
xlabel(strcat('simulation time', str_t, ' [s]'))
ylabel(strcat('position', str_x, ',', str_y, ' [m]'))
ylim([-4 10])
L = legend(str_x, str_y);
set(L, 'Interpreter', 'latex')
grid on
box on
subplot(4,4,[3 4])
hold on
 plot(t,xx(3,1:end-1) , 'r','Linewidth',1);
xlabel(strcat('simulation time', str_t, ' [s]'))
ylabel(strcat('velocity', str_v, ' [m/s]'))
ylim([-2 2])
grid on
box on
subplot(4,4,[5 6])
hold on
 plot(t,xx(4,1:end-1) , 'r','Linewidth',1);
xlabel(strcat('simulation time', str_t, ' [s]'))
ylabel(strcat('orientation', str_theta, ' [rad]'))
ylim([-0.3 1.8])
grid on
box on
subplot(4,4,[7 8])
hold on
 plot(t,xx(5,1:end-1) , 'r','Linewidth',1);
xlabel(strcat('simulation time', str_t, ' [s]'))
ylabel(strcat('steering angle', str_delta, ' [rad]'))
ylim([-1 1])
grid on
box on
subplot(4,4,[9 10])
hold on
plot(t,ucl2(:,2) , 'r','Linewidth',1);
xlabel(strcat('simulation time', str_t, ' [s]'))
ylabel(strcat('acceleration', str_v_dot, ' [$\mathrm{m/s^2}$]'))
ylim([-2 2])
grid on
box on
subplot(4,4,[11 12])
hold on
plot(t,ucl2(:,1) , 'r','Linewidth',1);
xlabel(strcat('simulation time', str_t, ' [s]'))
ylabel({'steering angular', strcat('velocity', str_delta_dot, ' [rad/s]')})
ylim([-2 2])
grid on
box on
subplot(4,4,[14 15])
hold on
plot(t,time_per_loop , 'r' ,'Linewidth',1);
xlabel(strcat('simulation time', str_t, ' [s]'))
ylabel('calculation time [ms]')
ylim([0 250])
grid on
hold off

figure(102)
hold on
plot(t,xx(1,1:end-1) , 'r' ,'Linewidth',3);
plot(t,xx(3,1:end-1) , 'b' ,'Linewidth',3);
legend('y_e','\theta_e')
xlabel('t')
ylabel('states')
grid on
hold off

figure(103)
plot(t,xx(3,1:end-1) , 'r' ,'Linewidth',3);
xlabel('t')
ylabel('theta_e')
grid on
hold off
%% 駐車失敗した初期位置
figure(147)
plot(x0_fai,y0_fai,'r.');
hold on
% 障害物の描画
index = 0;
for i = 1:poly_num
    x_vertex = [vertex(index+1:index+vertex_num(i),1);
        vertex(index+1,1)];
    y_vertex = [vertex(index+1:index+vertex_num(i),2);
        vertex(index+1,2)];
    plot(x_vertex(1:end),y_vertex(1:end),'-k');
    index = index+vertex_num(i);
end
xlabel('X [m]')
ylabel('Y [m]')
xlim([0,10])
ylim([-5,3])
hold off

%% 初期位置全部
figure(148)
plot(x0_all,y0_all,'r.');
hold on
% 障害物の描画
index = 0;
for i = 1:poly_num
    x_vertex = [vertex(index+1:index+vertex_num(i),1);
        vertex(index+1,1)];
    y_vertex = [vertex(index+1:index+vertex_num(i),2);
        vertex(index+1,2)];
    plot(x_vertex(1:end),y_vertex(1:end),'-k');
    index = index+vertex_num(i);
end
xlabel('X [m]')
ylabel('Y [m]')
xlim([0,10])
ylim([-5,3])
hold off

%% 最悪計算時間分布(駐車成功した初期位置)
figure(151)
plot(x0_suc,y0_suc,'r.');
x = x0_suc;
y = y0_suc;
sz = 10;
c = peak_time_array_suc(1:num_success);
scatter(x,y,sz,c,'filled')
colorbar

% time_per_loop_array_suc = [time_per_loop_array_suc, time_per_loop];
% peak_time_array_suc = [peak_time_array_suc; max(time_per_loop(1:end,1))];
% average_time_array_suc = [average_time_array_suc; average_mpc_time * 1000];

hold on

% 障害物の描画
index = 0;
for i = 1:poly_num
    x_vertex = [vertex(index+1:index+vertex_num(i),1);
        vertex(index+1,1)];
    y_vertex = [vertex(index+1:index+vertex_num(i),2);
        vertex(index+1,2)];
    plot(x_vertex(1:end),y_vertex(1:end),'-k');
    index = index+vertex_num(i);
end
xlabel('X [m]')
ylabel('Y [m]')
xlim([0,10])
ylim([-5,3])
hold off

%% 平均計算時間分布(駐車成功した初期位置)
figure(152)
plot(x0_suc,y0_suc,'r.');
x = x0_suc;
y = y0_suc;
sz = 10;
c = average_time_array_suc(1:num_success);
scatter(x,y,sz,c,'filled')
colorbar

% time_per_loop_array_suc = [time_per_loop_array_suc, time_per_loop];
peak_time_array_suc = [peak_time_array_suc; max(time_per_loop(1:end,1))];
average_time_array_suc = [average_time_array_suc; average_mpc_time * 1000];

hold on
% 障害物の描画
index = 0;
for i = 1:poly_num
    x_vertex = [vertex(index+1:index+vertex_num(i),1);
        vertex(index+1,1)];
    y_vertex = [vertex(index+1:index+vertex_num(i),2);
        vertex(index+1,2)];
    plot(x_vertex(1:end),y_vertex(1:end),'-k');
    index = index+vertex_num(i);
end
xlabel('X [m]')
ylabel('Y [m]')
xlim([0,10])
ylim([-5,3])
hold off

%% 駐車経路の描画
 figure(150)
 temp_iter = 1;
 x1 = xxx(1,:,1);
 y1 = xxx(2,:,1);

 plot(x1,y1,'k','Linewidth',1)
 hold on
 count_loop = 0;
for k = 1:count 
    [line_x, line_y] = get_rec_vertex(xx(:,k),l_car,w_car,vehicle_model);
    line_x = [line_x; line_x(1)];
    line_y = [line_y; line_y(1)];
    if k == 1
        tmp_line_x = line_x;
        tmp_line_y = line_y;
    end
    if 2<=k && k<=count-1 %&& rem(k,8) ==1 
        plot(line_x(1:end), line_y(1:end), 'b','Linewidth',0.1);
    elseif k==1 || k==count
        plot(tmp_line_x(1:end), tmp_line_y(1:end), 'r','Linewidth',2);
        plot(line_x(1:end), line_y(1:end), 'r','Linewidth',2);
    end
    count_loop = count_loop + 1;
 end
 temp_iter = temp_iter + 1;
 xlabel('X [m]')
 ylabel('Y [m]')
 xlim([-2,22])
 ylim([-6,4])
index = 0;
for i = 1:poly_num
    x_vertex = [vertex(index+1:index+vertex_num(i),1); vertex(index+1,1)];
    y_vertex = [vertex(index+1:index+vertex_num(i),2); vertex(index+1,2)];
    plot(x_vertex(1:end),y_vertex(1:end),'-k');
    index = index+vertex_num(i);
end
for i = 1:circle_num
    circle_x = [];
    circle_y = [];
    for j = 1:1000
        circle_x = [circle_x; circle(i,1) + circle(i,3)*cos(2*pi*j/1000)];
        circle_y = [circle_y; circle(i,2) + circle(i,3)*sin(2*pi*j/1000)];
    end
    p_obs_c = plot(circle_x(1:end), circle_y(1:end), 'k','Linewidth',1);
    hold on
end 
grid on
hold off
 %% Projected C-space上の障害物の座標軌跡
 
 figure(160)
 circle_x = zeros(1000,1);
 circle_y = zeros(1000,1);
 line_obs_x = zeros(count-1);
 line_obs_y = zeros(count-1);
 for k = 1:1000
     circle_x(k) = [w_car/sqrt(2)*cos(2*pi*k/1000)];
     circle_y(k) = [w_car/sqrt(2)*sin(2*pi*k/1000)];
 end
 plot(circle_x, circle_y, 'k')
 xlim([-2 2])
 ylim([-2 2])
 xlabel('X [m]')
 ylabel('Y [m]')
 hold on
 
 line_obs_x = array_projected_pos_car(1:2:end);
 line_obs_y = array_projected_pos_car(2:2:end);
 plot(line_obs_x, line_obs_y, '-ro', 'MarkerFaceColor','r')
 plot(line_obs_x(1), line_obs_y(1), '-bo', 'MarkerSize', 20)
 plot(line_obs_x(end), line_obs_y(end), '-bo', 'MarkerSize', 20)
 text(line_obs_x(1), line_obs_y(1), 'initial')
 text(line_obs_x(end), line_obs_y(end), 'final')
 hold on
 grid on
 hold off    
%% gif作成用
% 走行経路
figure(107)
f_image = gcf;
f_image.Position(3) = f_image.Position(3) * 1;
f_image.Position(4) = f_image.Position(4) * 2;
f_image.Color = 'w';
tt = linspace(1,total_sim+1,total_sim+1);

subplot(5,1,[1 2 3 4])
p_traj = [];
model_car = [];
p1 = [];
for i = 1:NumLoop
    x = xxx(1,tt,i);
    y = xxx(2,tt,i);
     planned_trajectory = xxx1(:,:,tt(1:end-1),i);
     plot(x,y,'k','Linewidth',0.5)
    hold on
   p_traj = [p_traj; plot(planned_trajectory(:,1,1),planned_trajectory(:,2,1),'bo','MarkerSize',3)];
    [line_x, line_y] = get_rec_vertex(xxx(:,1,i),l_car,w_car,vehicle_model);
    line_x = [line_x; line_x(1)];
    line_y = [line_y; line_y(1)];
    model_car = [model_car; plot(line_x(1:end), line_y(1:end), 'k','Linewidth',1)]; 
    p1 = [p1; plot(x(1),y(1),'o','MarkerFaceColor','k','MarkerEdgeColor','k')]; % 逐次更新するオブジェクト１
end

% distance = plot([p_start(1,1);p_end(1,1)],[p_start(2,1);p_end(2,1)],'b','Linewidth',2);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% goal plot%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    [line_x, line_y] = get_rec_vertex(x_goal,l_car,w_car,vehicle_model);
    line_x = [line_x; line_x(1)];
    line_y = [line_y; line_y(1)];
    
    plot(line_x(1:end), line_y(1:end), 'r','Linewidth',1)
    hold on
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    
    xlim([-2,22])
    ylim([-4,8])
    xlabel('X [m]')
    ylabel('Y [m]')
    axis equal
% 障害物の描画
index = 0;
for i = 1:poly_num
    x_vertex = [vertex(index+1:index+vertex_num(i),1);
        vertex(index+1,1)];
    y_vertex = [vertex(index+1:index+vertex_num(i),2);
        vertex(index+1,2)];
    plot(x_vertex(1:end),y_vertex(1:end),'-k');
    index = index+vertex_num(i);
end
for i = 1:circle_num
    circle_x = [];
    circle_y = [];
    for j = 1:1000
        circle_x = [circle_x; circle(i,1) + circle(i,3)*cos(2*pi*j/1000)];
        circle_y = [circle_y; circle(i,2) + circle(i,3)*sin(2*pi*j/1000)];
    end
    p_obs_c = plot(circle_x(1:end), circle_y(1:end), 'k','Linewidth',1);
    hold on
end 
hold off
pbaspect([1 1 1])


subplot(5,1,5)
p4 = [];
for i = 1:NumLoop
    plot(t(1:end),time_per_loop_array(:,i))
    grid on
    hold on
    p4 = [p4; plot(t(1),time_per_loop_array(1,i) ,'o','MarkerFaceColor','red')]; % 逐次更新するオブジェクト３
end
yline(T*1000,'red');
ylim([0 900])
xlabel('simulation time [s]')
ylabel('calculation time [ms]')
grid on
hold off

% subplot(5,1,5)
% plot(t(1:end),dis_array(1:end-1,1))
% grid on
% hold on
% p4 = plot(t(1)/5,dis_array(1),'o','MarkerFaceColor','blue', 'MarkerEdgeColor', 'blue');
% % ylim([0 0.5])
% xlabel('simulation time [s]')
% ylabel('dinstance [m]')
% text_distance = text(20,1.5,{'distance',strcat(num2str(dis_array(1)),' m')});
% hold off
% % % % pbaspect([3 1 1])


filename = 'simulation_result.gif'; % Specify the output file name
frame = getframe(gcf); % Figure 画面をムービーフレーム（構造体）としてキャプチャ
tmp = frame2im(frame); % 画像に変更
[A,map] = rgb2ind(tmp,256); % RGB -> インデックス画像に
imwrite(A,map,filename,'gif','LoopCount',Inf,'DelayTime',T);

for k = 2:length(x)-1
    % オブジェクト１のデータ更新
    for i = 1:NumLoop
        planned_trajectory = xxx1(:,:,tt(1:end-1),i);
        p_traj(i).XData = planned_trajectory(:,1,k);
        p_traj(i).YData = planned_trajectory(:,2,k);
        x = xxx(1,tt,i);
        y = xxx(2,tt,i);
        p1(i).XData = x(k);
        p1(i).YData = y(k);
        [line_x, line_y] = get_rec_vertex(xxx(:,k,i),l_car,w_car,vehicle_model);
        line_x = [line_x; line_x(1)];
        line_y = [line_y; line_y(1)];

        model_car(i).XData = line_x(1:end);
        model_car(i).YData = line_y(1:end);

        % オブジェクト２のデータ更新
        p4(i).XData = t(k);
        p4(i).YData = time_per_loop_array(k,i);
%         p4(i).YData = dis_array(k);
        
        if length(obs_r) >= 1 && obstacle_mode == 1
            for i = 1:length(obs_r)
                 circle_x = [];
                 circle_y = [];
                 for j = 1:1000
                     circle_x = [circle_x; obs_c(i,1) + obs_r(i)*cos(2*pi*j/1000) + v_obs*k*T*cos(v_theta)];
                     circle_y = [circle_y; obs_c(i,2) + obs_r(i)*sin(2*pi*j/1000) + v_obs*k*T*sin(v_theta)];
                 end
                 p_obs_c.XData = circle_x;
                 p_obs_c.YData = circle_y;
            end
        end
    end
    
    %%% for distance
%     distance.XData = [p_start(1,k);p_end(1,k)];
%     distance.YData = [p_start(2,k);p_end(2,k)];
%     
%     delete(text_distance);
%     text_distance = text(20,1.5,{'distance',strcat(num2str(dis_array(k)),' m')});
    %%%

    drawnow % 描画更新
  frame = getframe(gcf); % Figure 画面をムービーフレーム（構造体）としてキャプチャ
    tmp = frame2im(frame); % 画像に変更
    [A,map] = rgb2ind(tmp,256); % RGB -> インデックス画像に
     imwrite(A,map,filename,'gif','WriteMode','append','DelayTime',T);% 画像をアペンド

end
writeAnimation('myFile.gif')
delete(f_image)

%%
% 経路の更新
figure(188)

f_image = gcf;
f_image.Position(3) = f_image.Position(3) * 0.5;
f_image.Color = 'w';
tt = linspace(1,total_sim+1,total_sim+1);

subplot(5,1,[1 2 3 4])
box on
x = xxx(1,tt,1);
y = xxx(2,tt,1);
planned_trajectory = xxx1(:,:,tt(1:end-1),:);
plot(x,y,'k','Linewidth',0.5)
hold on
p_traj = plot(planned_trajectory(:,1,1,1),planned_trajectory(:,2,1,1),'bo','MarkerSize',3);

model_car = [];

for i = 1:N+1
    x_a = [planned_trajectory(i,1,1) + (l_car-overhang)*cos(planned_trajectory(i,4,1)) - w_car/2*sin(planned_trajectory(i,4,1)); planned_trajectory(i,2,1) + (l_car-overhang)*sin(planned_trajectory(i,4,1)) + w_car/2*cos(planned_trajectory(i,4,1))];
    x_b = [planned_trajectory(i,1,1) + (l_car-overhang)*cos(planned_trajectory(i,4,1)) + w_car/2*sin(planned_trajectory(i,4,1)); planned_trajectory(i,2,1) + (l_car-overhang)*sin(planned_trajectory(i,4,1)) - w_car/2*cos(planned_trajectory(i,4,1))];
    x_c = [planned_trajectory(i,1,1) - overhang*cos(planned_trajectory(i,4,1)) + w_car/2*sin(planned_trajectory(i,4,1)); planned_trajectory(i,2,1) - overhang*sin(planned_trajectory(i,4,1)) - w_car/2*cos(planned_trajectory(i,4,1))];
    x_d = [planned_trajectory(i,1,1) - overhang*cos(planned_trajectory(i,4,1)) - w_car/2*sin(planned_trajectory(i,4,1)); planned_trajectory(i,2,1) - overhang*sin(planned_trajectory(i,4,1)) + w_car/2*cos(planned_trajectory(i,4,1))];

    line_x = [x_a(1,1); x_b(1,1); x_c(1,1); x_d(1,1); x_a(1,1)];
    line_y = [x_a(2,1); x_b(2,1); x_c(2,1); x_d(2,1); x_a(2,1)];
    
    if i==1
        model_car = [model_car; plot(line_x(1:end), line_y(1:end), 'k','Linewidth',2)];
    elseif i>1
        model_car = [model_car; plot(line_x(1:end), line_y(1:end), 'b','Linewidth',0.5)];
    end
end

p1 = plot(x(1),y(1),'o','MarkerFaceColor','k','MarkerEdgeColor','k'); % 逐次更新するオブジェクト１


% distance = plot([p_start(1,1);p_end(1,1)],[p_start(2,1);p_end(2,1)],'b','Linewidth',2);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%% goal plot%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    x_a = [x_goal(1) + (l_car-overhang)*cos(x_goal(4)) - w_car/2*sin(x_goal(4)); x_goal(2) + (l_car-overhang)*sin(x_goal(4)) + w_car/2*cos(x_goal(4))];
    x_b = [x_goal(1) + (l_car-overhang)*cos(x_goal(4)) + w_car/2*sin(x_goal(4)); x_goal(2) + (l_car-overhang)*sin(x_goal(4)) - w_car/2*cos(x_goal(4))];
    x_c = [x_goal(1) - overhang*cos(x_goal(4)) + w_car/2*sin(x_goal(4)); x_goal(2) - overhang*sin(x_goal(4)) - w_car/2*cos(x_goal(4))];
    x_d = [x_goal(1) - overhang*cos(x_goal(4)) - w_car/2*sin(x_goal(4)); x_goal(2) - overhang*sin(x_goal(4)) + w_car/2*cos(x_goal(4))];
    
    line_x = [x_a(1,1); x_b(1,1); x_c(1,1); x_d(1,1); x_a(1,1)];
    line_y = [x_a(2,1); x_b(2,1); x_c(2,1); x_d(2,1); x_a(2,1)];
    
%     plot(line_x(1:end), line_y(1:end), 'b','Linewidth',1)
    hold on
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    
    xlim([-1 11])
    ylim([-7 5])
%     xlim([-1 25]) % 路肩障害物回避
%     ylim([-5 5])
%     xlim([-1 12])
%     ylim([-1 14])
    xlabel('X [m]')
    ylabel('Y [m]')
%  if obs_shape(3) == 1
%      num_obs = num_obs * 4;
%  end

% 障害物の描画
index = 0;
for i = 1:poly_num
    x_vertex = [vertex(index+1:index+vertex_num(i),1);
        vertex(index+1,1)];
    y_vertex = [vertex(index+1:index+vertex_num(i),2);
        vertex(index+1,2)];
    plot(x_vertex(1:end),y_vertex(1:end),'-k');
    index = index+vertex_num(i);
end
for i = 1:circle_num
    circle_x = [];
    circle_y = [];
    for j = 1:1000
        circle_x = [circle_x; circle(i,1) + circle(i,3)*cos(2*pi*j/1000)];
        circle_y = [circle_y; circle(i,2) + circle(i,3)*sin(2*pi*j/1000)];
    end
    p_obs_c = plot(circle_x(1:end), circle_y(1:end), 'k','Linewidth',1);
    hold on
end 
hold off
pbaspect([1 1 1])


subplot(5,1,5)

plot(1:NumLoop,time_per_loop_array(:,:))
grid on
hold on
p4 = plot(1,time_per_loop_array(1,1) ,'o','MarkerFaceColor','red'); % 逐次更新するオブジェクト３

% ylim([0 200])
xlabel('number of iteration')
ylabel('calculation time [ms]')
hold off


filename = 'iteration_result.gif'; % Specify the output file name
frame = getframe(gcf); % Figure 画面をムービーフレーム（構造体）としてキャプチャ
tmp = frame2im(frame); % 画像に変更
[A,map] = rgb2ind(tmp,256); % RGB -> インデックス画像に
imwrite(A,map,filename,'gif','LoopCount',Inf,'DelayTime',T);

% オブジェクト１のデータ更新
for i = 2:NumLoop
    planned_trajectory = xxx1(:,:,tt(1:end-1),i);
    p_traj.XData = planned_trajectory(:,1,1);
    p_traj.YData = planned_trajectory(:,2,1);
    
    for j = 1:N+1
        x_a = [planned_trajectory(j,1,1) + (l_car-overhang)*cos(planned_trajectory(j,4,1)) - w_car/2*sin(planned_trajectory(j,4,1)); planned_trajectory(j,2,1) + (l_car-overhang)*sin(planned_trajectory(j,4,1)) + w_car/2*cos(planned_trajectory(j,4,1))];
        x_b = [planned_trajectory(j,1,1) + (l_car-overhang)*cos(planned_trajectory(j,4,1)) + w_car/2*sin(planned_trajectory(j,4,1)); planned_trajectory(j,2,1) + (l_car-overhang)*sin(planned_trajectory(j,4,1)) - w_car/2*cos(planned_trajectory(j,4,1))];
        x_c = [planned_trajectory(j,1,1) - overhang*cos(planned_trajectory(j,4,1)) + w_car/2*sin(planned_trajectory(j,4,1)); planned_trajectory(j,2,1) - overhang*sin(planned_trajectory(j,4,1)) - w_car/2*cos(planned_trajectory(j,4,1))];
        x_d = [planned_trajectory(j,1,1) - overhang*cos(planned_trajectory(j,4,1)) - w_car/2*sin(planned_trajectory(j,4,1)); planned_trajectory(j,2,1) - overhang*sin(planned_trajectory(j,4,1)) + w_car/2*cos(planned_trajectory(j,4,1))];

        line_x = [x_a(1,1); x_b(1,1); x_c(1,1); x_d(1,1); x_a(1,1)];
        line_y = [x_a(2,1); x_b(2,1); x_c(2,1); x_d(2,1); x_a(2,1)];
        
        model_car(j).XData = line_x(1:end); %[model_car; plot(line_x(1:end), line_y(1:end), 'k','Linewidth',1)]; 
        model_car(j).YData = line_y(1:end);
    end
    
    % オブジェクト２のデータ更新
    p4.XData = i;
    p4.YData = time_per_loop_array(1,i);
%         p4(i).YData = dis_array(k);

    if length(obs_r) >= 1 && obstacle_mode == 1
        for i = 1:length(obs_r)
             circle_x = [];
             circle_y = [];
             for j = 1:1000
                 circle_x = [circle_x; obs_c(i,1) + obs_r(i)*cos(2*pi*j/1000) + v_obs*k*T*cos(v_theta)];
                 circle_y = [circle_y; obs_c(i,2) + obs_r(i)*sin(2*pi*j/1000) + v_obs*k*T*sin(v_theta)];
             end
             p_obs_c.XData = circle_x;
             p_obs_c.YData = circle_y;
        end
    end
    
    drawnow % 描画更新

    frame = getframe(gcf); % Figure 画面をムービーフレーム（構造体）としてキャプチャ
    tmp = frame2im(frame); % 画像に変更
    [A,map] = rgb2ind(tmp,256); % RGB -> インデックス画像に
    imwrite(A,map,filename,'gif','WriteMode','append','DelayTime',0.2);% 画像をアペンド
end
    
    %%% for distance
%     distance.XData = [p_start(1,k);p_end(1,k)];
%     distance.YData = [p_start(2,k);p_end(2,k)];
%     
%     delete(text_distance);
%     text_distance = text(20,0.2,{'distance',strcat(num2str(dis_array(k)),' m')});
%     delete(text_distance_2);
%     text_distance_2 = text(20,2.75,{'distance',strcat(num2str(dis_array(k)),' m')});
    %%%

delete(f_image)

%%　出力ログ
%% 計算時間の表示
fprintf('finish time\n');
for i = 1:NumLoop
    total_time_array(i) = sum(time_per_loop_array(:,i));
    fprintf('Loop %d:%10.2f s\n', i, finish_time_array(i));
end
writematrix(finish_time_array, 'finish_time.xlsx');
writematrix(total_time_array, 'total_time.xlsx');
writematrix(average_time_array, 'average_time.xlsx');
writematrix(peak_time_array, 'peak_time.xlsx');
fprintf('min         :%10.1f s\n', min(finish_time_array));
fprintf('20%%tile     :%10.1f s\n', prctile(finish_time_array, 20));
fprintf('1st quartile:%10.1f s\n', prctile(finish_time_array, 25));
fprintf('median      :%10.1f s\n', prctile(finish_time_array, 50));
fprintf('3rd quartile:%10.1f s\n', prctile(finish_time_array, 75));
fprintf('80%%tile     :%10.1f s\n', prctile(finish_time_array, 80));
fprintf('max         :%10.1f s\n', max(finish_time_array));
fprintf('average     :%10.1f s\n', mean(finish_time_array));
fprintf('total calculation time\n');
fprintf('min         :%10.4f ms\n', min(total_time_array));
fprintf('20%%tile     :%10.4f ms\n', prctile(total_time_array, 20));
fprintf('1st quartile:%10.4f ms\n', prctile(total_time_array, 25));
fprintf('median      :%10.4f ms\n', prctile(total_time_array, 50));
fprintf('3rd quartile:%10.4f ms\n', prctile(total_time_array, 75));
fprintf('80%%tile     :%10.4f ms\n', prctile(total_time_array, 80));
fprintf('max         :%10.4f ms\n', max(total_time_array));
fprintf('average     :%10.4f ms\n', mean(total_time_array));
%%
labels = {'Proposed 1', 'Proposed 2', 'Proposed 3',...
    'Proposed 4' };
figure(1)
% average_time_array=readmatrix('all_average_time.xlsx');
% boxplot(average_time_array,'Labels',labels);
boxplot(average_time_array);
ylim([0 350])
% xlabel('Proposed 1          Proposed 2          Conventional 1          Conventional 2')
ylabel('average CPU time [ms]') 
hold off
fprintf('average calculation time\n');
fprintf('min         :%10.4f ms\n', min(average_time_array));
fprintf('20%%tile     :%10.4f ms\n', prctile(average_time_array, 20));
fprintf('1st quartile:%10.4f ms\n', prctile(average_time_array, 25));
fprintf('median      :%10.4f ms\n', prctile(average_time_array, 50));
fprintf('3rd quartile:%10.4f ms\n', prctile(average_time_array, 75));
fprintf('80%%tile     :%10.4f ms\n', prctile(average_time_array, 80));
fprintf('max         :%10.4f ms\n', max(average_time_array));
fprintf('average     :%10.4f ms\n', mean(average_time_array));
figure(2)
% peak_time_array=readmatrix('all_peak_time.xlsx');
% boxplot(peak_time_array,'Labels',labels);
boxplot(peak_time_array);
ylim([0 5000])
% xlabel('Proposed 1          Proposed 2          Conventional 1          Conventional 2')
ylabel('worst-case CPU time [ms]')
hold off
fprintf('peak calculation time\n');
fprintf('min         :%10.4f ms\n', min(peak_time_array));
fprintf('20%%tile     :%10.4f ms\n', prctile(peak_time_array, 20));
fprintf('1st quartile:%10.4f ms\n', prctile(peak_time_array, 25));
fprintf('median      :%10.4f ms\n', prctile(peak_time_array, 50));
fprintf('3rd quartile:%10.4f ms\n', prctile(peak_time_array, 75));
fprintf('80%%tile     :%10.4f ms\n', prctile(peak_time_array, 80));
fprintf('max         :%10.4f ms\n', max(peak_time_array));
fprintf('average     :%10.4f ms\n', mean(peak_time_array));