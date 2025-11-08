clc;

pre_time = 4;
dt = 0.2;
x = 0;
y = 0;
theta = 0;
v = 80;
w = pi/10;

car_x_len = 42; % 车长cm
car_y_len = 30; % 车宽cm
car_z_len = 28; % 车高cm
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
elseif abs(w)>=pi/2
    error("转向角不能大于pi/2!!!");
end

d_back_axle = center_x - back_axle; % 后轴距离重心的距离 cm
r = d_back_axle/tan(w);     % 转弯半径 cm
% disp(["r: ",r]);
circle_center = [back_axle,r];      % 弯道的圆心坐标
disp(["转弯圆心坐标：",circle_center]);
W = v/r;    % 角速度rad/s
disp(["W:",W]);


trajectory_list1 = pre_model_1(x,y,theta,v,w,W,circle_center);
trajectory_list2 = pre_model_2(x,y,theta,v,W);
subplot(1,1,1);
xlim([-100 100]);
ylim([-100 100]);
axis equal;
hold on;
[drawcarpoints,racecar_property]=racecar_model(x,y,theta,v,w);
plot(drawcarpoints(:,1),drawcarpoints(:,2),'-k');
plot(trajectory_list1(:,1),trajectory_list1(:,2),'--b');
plot(trajectory_list2(:,1),trajectory_list2(:,2),'--g');
legend('racecar model','zhuanxiang trajectory','Reference DWA trajectory');

%% 子函数
function after_list = myROT(before_list,theta)
% 旋转矩阵
% before_list: 输入的点列表，nx2的矩阵，n>=1
% theta: 旋转的角度 rad ，顺时针为正方向

R = [cos(theta),-sin(theta);
    sin(theta),cos(theta)];
after_list = before_list*R;
end
function trajectory_list = pre_model_1(x,y,theta,v,w,W,circle_center)
% 通过计算转弯圆心的方式，确定预测轨迹
% x: 小车x坐标
% y: 小车y坐标
% theta: 小车水平夹角rad
% v: 预测的速度cm/s
% w: 预测的转角rad
% W: 角速度rad/s
pre_time = 4;
dt = 0.2;


current_p = [x y];
trajectory_list = current_p;
time0 = 0;
while time0<pre_time
    time0 = time0 + dt;
    theta_ = theta+time0*W;
    xuanzhuan_p = current_p - circle_center;
    new_p = myROT(xuanzhuan_p,-theta_);
    trajectory_list = cat(1,trajectory_list,new_p+circle_center);
end

end
function trajectory_list = pre_model_2(x,y,theta,v,w)
% 根据上一点的位置速度信息预测下一点
% x: 小车x坐标
% y: 小车y坐标
% theta: 小车水平夹角rad
% v: 预测的速度cm/s
% w: 角速度rad/s
current_p = [x y theta v w];
pre_time = 4;
dt = 0.2;

trajectory_list = current_p;
time0 = 0;
while time0<pre_time
    time0 = time0 + dt;
    end_point = current_p;
    end_point(3) = w*dt + current_p(3);
    end_point(1) = end_point(1)+v*dt*cos(end_point(3));
    end_point(2) = end_point(2)+v*dt*sin(end_point(3));
    end_point(4) = v;
    end_point(5) = w;
    trajectory_list = cat(1,trajectory_list,end_point);
    current_p = end_point;
end
end