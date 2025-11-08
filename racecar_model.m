function [drawcarpoints,racecar_property] = racecar_model(base_x,base_y,base_theta,v,w)
% 绘制小车模型
% base_x: 重心x坐标
% base_y: 重心y坐标
% base_theta: 小车与水平线的夹角(0-2pi)
% v: 小车速度 (cm/s)
% w: 小车转向角(rad)
racecar_property.x=base_x;
racecar_property.y=base_y;
racecar_property.base_theta=base_theta;
racecar_property.v=v;   % 速度
racecar_property.w=w;   % 转向角

base_theta = -base_theta;   % 变换一下旋转方向

car_x_len = 42; % 车长cm
car_y_len = 30; % 车宽cm
car_z_len = 28; % 车高cm
car_wheel_len = 4;  % 车轮长（厚）
car_wheel_radius = 5; % 车轮半径
center_x = 0;   % 重心x
center_y = 0;   % 重心y

car_front = car_x_len/2 - center_x;
car_back = car_front - car_x_len;

wheelbase = 30; % 轴距
front_axle = 15; % 前轴x坐标
back_axle = front_axle - wheelbase; % 后轴x坐标

min_allowed_w = pi/180;
if abs(w)<min_allowed_w
    w=0;
    r = inf; % 转弯半径 cm
elseif abs(w)>=pi/2
    error("转向角不能大于pi/2!!!");
end


%% 前左右轮为转向轮，后左右轮不转向
if w>0  % 左转
    d_back_axle = center_x - back_axle; % 后轴距离重心的距离 cm
    r = d_back_axle/tan(w);     % 转弯半径 cm
    disp(["r: ",r]);
    circle_center = [back_axle,r];      % 弯道的圆心坐标
    % 求前左轮转角
    f_l_theta = -atan(wheelbase/(r-car_y_len/2));
    disp(f_l_theta);
    % 求前右轮转角
    f_r_theta = -atan(wheelbase/(r+car_y_len/2));
    disp(f_r_theta);
elseif w<0  % 右转
    d_back_axle = center_x - back_axle; % 后轴距离重心的距离 cm
    r = d_back_axle/tan(w);     % 转弯半径 cm
    disp(["r: ",r]);
    circle_center = [back_axle,r];      % 弯道的圆心坐标
    % 求前左轮转角
    f_l_theta = atan(wheelbase/(-r+car_y_len/2));
    disp(f_l_theta);
    % 求前右轮转角
    f_r_theta = atan(wheelbase/(-r-car_y_len/2));
    disp(f_r_theta);
elseif w==0
    r = inf;
    circle_center=[];
    f_l_theta=0;
    f_r_theta=0;
end
racecar_property.r=r;
racecar_property.f_l_theta=f_l_theta;
racecar_property.f_r_theta=f_r_theta;

car_model_keyPoints = [center_x 0;car_front 0;car_front car_y_len/2];
f_l_w_keyPoints = draw_wheel(front_axle,car_y_len/2,car_wheel_len,car_wheel_radius,f_l_theta);
car_model_keyPoints = cat(1,car_model_keyPoints,f_l_w_keyPoints);
b_l_w_keyPoints = draw_wheel(back_axle,car_y_len/2,car_wheel_len,car_wheel_radius,0);
car_model_keyPoints = cat(1,car_model_keyPoints,b_l_w_keyPoints);

car_model_keyPoints = cat(1,car_model_keyPoints,[car_back car_y_len/2;car_back -car_y_len/2]);

b_r_w_keyPoints = draw_wheel(back_axle,-car_y_len/2,car_wheel_len,car_wheel_radius,0);
car_model_keyPoints = cat(1,car_model_keyPoints,b_r_w_keyPoints);
f_r_w_keyPoints = draw_wheel(front_axle,-car_y_len/2,car_wheel_len,car_wheel_radius,f_r_theta);
car_model_keyPoints = cat(1,car_model_keyPoints,f_r_w_keyPoints);
car_model_keyPoints = cat(1,car_model_keyPoints,[car_front -car_y_len/2;car_front 0]);

disp(size(car_model_keyPoints));
drawcarpoints = myROT(car_model_keyPoints,base_theta);
% disp("222");
drawcarpoints = drawcarpoints + [base_x base_y];
if ~isempty(circle_center)
    circle_center = myROT(circle_center,base_theta);
end
racecar_property.circle_center = circle_center;
% % 绘图
% subplot(1,1,1);
% xlim([-100 100]);
% ylim([-100 100]);
% axis equal;
% hold on;
% plot(circle_center(1,1),circle_center(1,2),"xr");
% plot(drawcarpoints(:,1),drawcarpoints(:,2),'-k');
% hold off;

%% 子函数
function after_list = myROT(before_list,theta)
% 旋转矩阵
% before_list: 输入的点列表，nx2的矩阵，n>=1
% theta: 旋转的角度 rad ，顺时针为正方向

R = [cos(theta),-sin(theta);
    sin(theta),cos(theta)];
after_list = before_list*R;
end
function points_list = draw_wheel(x,y,wlen,wradius,wtheta)
% 绘制轮子
% x: 中点x坐标
% y: 中点y坐标
% wlen: 轮子的长度（宽度）
% wradius: 轮子半径
% wtheta: 轮子前朝向与水平线的夹角(0-2pi)
% --------
% points_list: 轮子的各个关键点的坐标列表

wheel_list = [
    0 0;
    wradius 0;
    wradius wlen/2;
    -wradius wlen/2;
    -wradius -wlen/2;
    wradius -wlen/2;
    wradius 0;
    0 0;
    ];
points_list = myROT(wheel_list,wtheta) + [x y];
end

end
