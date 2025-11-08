clear all;
load("barricade_map.mat");

global current_point ROW COL Map robot
% 初始化机器人
% 速度
robot.max_v = 100; % 最大线速度cm/s
robot.min_v = 0;   % 最小速度
robot.max_w = pi/4;       % 最大角速度
% robot.min_w = 0;
% 加速度
robot.max_a_v = 150;       % 最大加速度cm/ss
robot.max_a_w = pi/3;      % 最大角加速度rad/ss
robot.dt = 0.2;
robot.max_angle_z = pi/6;  % 最大转角 rad
robot.predict_time = 4;    % s
robot.dv = 2;
robot.dw = pi/90;
robot.radius = 30;  % 机器人半径cm
robot.K_speed = 0.1;
robot.K_goal = 0.8;
robot.K_angle = 0;
robot.K_ob = 1;
% 相机视野角度，一侧的角度，rad
robot.scan_limit_sita = pi/6;
% 角度步长
robot.scan_deta = pi/360;
% 观测距离，超出距离则不显示，cm
robot.distance = 300;
% 观测步长,cm
robot.deta_d = 3;

% 初始化起点----[x,y,角度,速度,角速度]
% start_point = [285 75 0 0 0];
% start_point = [1400 75 0 0 0];
start_point = [1000 75 0 0 0];
current_point = start_point;


% 初始化地图
ROW = 570;
COL = 1700;
Map = zeros([ROW COL]);
red_barricade=barricade_map(:,1:2) + [10 285];
blue_barricade=barricade_map(:,3:4) + [10 285];

tt_radius=1;% 锥桶半径cm
for i=1:length(red_barricade)
    %     红色锥桶位置标记
    flag = 1;
    i_r = red_barricade(i,1);
    i_c = red_barricade(i,2);
    %Map(i_r,i_c)=flag;
    % 障碍物拓展
    if i_r-tt_radius>0&&i_r+tt_radius<=ROW&&i_c-tt_radius>0&&i_c+tt_radius<=COL
        Map(i_r-tt_radius:i_r+tt_radius,i_c-tt_radius:i_c+tt_radius)=flag;
    elseif i_r-tt_radius<=0&&i_c-tt_radius>0&&i_c+tt_radius<=COL
        Map(1:i_r+tt_radius,i_c-tt_radius:i_c+tt_radius)=flag;
    elseif i_r-tt_radius>0&&i_r+tt_radius<=ROW&&i_c-tt_radius<=0
        Map(i_r-tt_radius:i_r+tt_radius,1:i_c+tt_radius)=flag;
    elseif i_r+tt_radius>ROW&&i_c-tt_radius>0&&i_c+tt_radius<=COL
        Map(i_r-tt_radius:ROW,i_c-tt_radius:i_c+tt_radius)=flag;
    elseif i_r-tt_radius>0&&i_r+tt_radius<=ROW&&i_c+tt_radius>COL
        Map(i_r-tt_radius:i_r+tt_radius,i_c-tt_radius:COL)=flag;
    end

    %     蓝色锥桶位置标记
    flag = 2;
    i_r = blue_barricade(i,1);
    i_c = blue_barricade(i,2);
    %Map(i_r,i_c)=flag;
    % 障碍物拓展
    if i_r-tt_radius>0&&i_r+tt_radius<=ROW&&i_c-tt_radius>0&&i_c+tt_radius<=COL
        Map(i_r-tt_radius:i_r+tt_radius,i_c-tt_radius:i_c+tt_radius)=flag;
    elseif i_r-tt_radius<=0&&i_c-tt_radius>0&&i_c+tt_radius<=COL
        Map(1:i_r+tt_radius,i_c-tt_radius:i_c+tt_radius)=flag;
    elseif i_r-tt_radius>0&&i_r+tt_radius<=ROW&&i_c-tt_radius<=0
        Map(i_r-tt_radius:i_r+tt_radius,1:i_c+tt_radius)=flag;
    elseif i_r+tt_radius>ROW&&i_c-tt_radius>0&&i_c+tt_radius<=COL
        Map(i_r-tt_radius:ROW,i_c-tt_radius:i_c+tt_radius)=flag;
    elseif i_r-tt_radius>0&&i_r+tt_radius<=ROW&&i_c+tt_radius>COL
        Map(i_r-tt_radius:i_r+tt_radius,i_c-tt_radius:COL)=flag;
    end
end

% 绘图窗
% f1 = figure("Name","Map");
% f2 = figure("Name","camera");
% f3 = figure("Name","Up_view");


main_camera_loop();



