function [q1, q2, q3, q4, size1, size2, size3, size4] = get_obs_pos_ls(p1,p2,st,st_x,st_y,l_car,w_car)
% p1,p2は線分端点で，p1に集中させるように矩形をスライド 1×2
% st_x,st_yは車両を表す矩形頂点系列 　　　　　　　　　　4×1
% 出力のq1~q4はそれぞれ六角形を構成する矩形及び平行四辺形中心から見た障害物の相対座標
% size1~size4は矩形それぞれの大きさ size = [x軸方向長さ(l), y軸方向長さ(w)] 1×2
% これらのノルムがそのまま制約に扱われる -> { ||q_i||-w/sqrt(2) >= 0 }
% 衝突回避に扱うのは　矩形×２　平行四辺形×２
% 平行四辺形に対しては，矩形に変形するようせん断行列を扱う

%% 矩形１
% グローバル座標系
v1 = [st_x(1) st_y(1)];
v2 = [st_x(2) st_y(2)];
v3 = [st_x(3) st_y(3)];
v4 = [st_x(4) st_y(4)];

tmp_v1 = v1 - v2;
tmp_v2 = v2 - v2;
tmp_v3 = v3 - v2;
tmp_v4 = v4 - v2;

tmp_p1 = p1 - v2;
tmp_p2 = p2 - v2;

A_rot0 =[
    cos(st(4)) sin(st(4));
    -sin(st(4)) cos(st(4))];

% v2を原点としたローカル座標系
v1 = (A_rot0 * tmp_v1')';
v2 = (A_rot0 * tmp_v2')';
v3 = (A_rot0 * tmp_v3')';
v4 = (A_rot0 * tmp_v4')';
p1 = (A_rot0 * tmp_p1')';
p2 = (A_rot0 * tmp_p2')';

o1 = (v1 + v2 + v3 + v4)/4; % 矩形1中心
q1 = p1 - o1;
size1 = [l_car, w_car];

%% 矩形2
v11 = v1 + (p1-p2);
v22 = v2 + (p1-p2);
v33 = v3 + (p1-p2);
v44 = v4 + (p1-p2);

o2 = (v11 + v22 + v33 + v44)/4; % 矩形2中心
q2 = p1 - o2;
size2 = [l_car, w_car];

%% 平行四辺形1
% v2,v4,v22,v44で構成
% まず，v2を原点にして，方向をx軸にそろえるよう平行，回転を行う
% 次にせん断写像を行い，矩形へと変換
eta = atan(w_car/l_car);
A_rot1 = [
    cos(eta) sin(eta);
    -sin(eta) cos(eta)]; % -eta回転

tmp_v2 = A_rot1 * (v2 - v2)';
tmp_v4 = A_rot1 * (v4 - v2)';
tmp_v22 = A_rot1 * (v22 - v2)';
tmp_v44 = A_rot1 * (v44 - v2)';

tmp_p11 = A_rot1 * p1'; % p1,p2も同様に回転
tmp_p12 = A_rot1 * p2';
tmp_w3 = tmp_p11(2) - tmp_p12(2);

A_shear1 = [
    1 (tmp_p12(1)-tmp_p11(1))/(tmp_p11(2)-tmp_p12(2));
    0 1]; % せん断行列

v2 = (A_shear1 * tmp_v2)';
v4 = (A_shear1 * tmp_v4)';
v22 = (A_shear1 * tmp_v22)';
v44 = (A_shear1 * tmp_v44)';
tmp_p11 = (A_shear1 * tmp_p11)';

o3 =(v2 + v4 + v22 + v44)/4; % 平行四辺形1中心
q3 = tmp_p11 - o3;

w3 = sqrt(tmp_w3^2);
% w3 = sqrt((v22(2) - v2(2))^2);
l3 = sqrt(l_car^2 + w_car^2);
size3 = [l3, w3];

%% 平行四辺形2
A_rot2 = [
    cos(eta) -sin(eta);
    sin(eta) cos(eta)]; % eta回転

tmp_v1 = A_rot2 * (v1 - v3)';
tmp_v3 = A_rot2 * (v3 - v3)';
tmp_v11 = A_rot2 * (v11 - v3)';
tmp_v33 = A_rot2 * (v33 - v3)';

tmp_p21 = A_rot2 * (p1-v3)'; % p1,p2も同様に回転
tmp_p22 = A_rot2 * (p2-v3)';
tmp_w4 = tmp_p21(2) - tmp_p22(2);

A_shear2 = [
    1 (tmp_p22(1)-tmp_p21(1))/(tmp_p21(2)-tmp_p22(2));
    0 1]; % せん断行列

v1 = (A_shear2 * tmp_v1)';
v3 = (A_shear2 * tmp_v3)';
v11 = (A_shear2 * tmp_v11)';
v33 = (A_shear2 * tmp_v33)';
tmp_p21 = (A_shear2 * tmp_p21)';

o4 = (v1 + v3 + v11 + v33)/4; % 平行四辺形2中心
q4 = tmp_p21 - o4;

w4 = sqrt(tmp_w4^2);
l4 = l3;
size4 = [l4, w4];
end












