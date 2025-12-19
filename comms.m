clear all

%必要要素、状態st,入力con
st = [globalX,globalY,velocity,globalyaw,tireAngle]
con = [velocity, tireAngle] %ほんとは微分した値が必要
T = 0.2; % 制御周期
N = 25; % 予測ステップ
lf = 1.53; %ホイールベース
l_car = 2.395; % 車両長さ
w_car = 1.095; % 車両幅
%一時遅れ系の場合
K_v = 0.8; %どうやってこの値を定めたかは不明
K_delta = 0.8;
T_v = 0.3;        
T_delta = 0.3;
overhang = (l_car-lf)/2; %オーバーハング　前方後方同じと仮定？
rhs = [
        st(3)*cos(st(4));
        st(3)*sin(st(4));
       (K_v*con(2)-st(3))/T_v;
        st(3)/lf*sin(st(5));
       (K_delta*con(1)-st(5))/T_delta     % theta_2dot
       ]; 
