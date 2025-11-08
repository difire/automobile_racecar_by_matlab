function [red_down_point,blue_down_point] = open_virtual_camera(red_ba,blue_ba,current_point)
% 模拟单目相机、显示摄像头画面

global robot ax2
% 观测距离，超出距离则不显示，cm
distance = robot.distance;
% 观测步长,cm
deta_d = robot.deta_d;

% 观测角度列表
camera_degree_list = -robot.scan_limit_sita:robot.scan_deta:robot.scan_limit_sita;
% disp(camera_degree_list);

% 小车当前角度，
current_sita = current_point(1,3);
% figure(2)
% subplot(1,1,1);
% axis equal;
% hold on;
%% 转图像坐标系
% 虚拟相机焦距F = (PxD)/W;P-像素长度，D-实际距离，W-实际长度
% P = (FxW)/D;
F = 37.524;
car_height = 30;
zhuitong_H = 63;
zhuitong_W = 28;
barricade_shape = [0 0;0 -car_height;zhuitong_W/2 -car_height;zhuitong_W/2 zhuitong_H-car_height;-zhuitong_W/2 zhuitong_H-car_height;-zhuitong_W/2 -car_height;0 -car_height;];
pic_red_point=[];% 图片中红色锥桶位置
if isempty(red_ba)
    
else
    red_ba=red_ba - [current_sita,0];
    
    for i=1:length(red_ba(:,1))
        theta__ = red_ba(i,1);
        d__ = red_ba(i,2);
        k__ = -1;%*theta__/abs(theta__);
        x=d__*sin(theta__);
        y=d__*cos(theta__);
%         y_ = d__/cos(theta__);
        P = k__*F*x/d__;% 计算像素宽度
        S = abs(P/x);
        pic_red_point=cat(1,pic_red_point,[P,S,y,x,d__]);
    
    end
    pic_red_point = sort(pic_red_point,5,"ascend");
    pic_red_point = pic_red_point(:,1:4);
end

pic_blue_point=[];% 图片中蓝色锥桶位置
if isempty(blue_ba)
    
else
    blue_ba=blue_ba - [current_sita,0];
    for i=1:length(blue_ba(:,1))
        theta__ = blue_ba(i,1);
        d__ = blue_ba(i,2);
        k__ = -1;%*theta__/abs(theta__);
        x=d__*sin(theta__);
        y=d__*cos(theta__);
%         y_ = d__/cos(theta__);
        P = k__*F*x/d__;% 计算像素宽度
        S = abs(P/x);
        pic_blue_point=cat(1,pic_blue_point,[P,S,y,x,d__]);
    end
    pic_blue_point = sort(pic_blue_point,5,"ascend");
    pic_blue_point = pic_blue_point(:,1:4);
end

subplot(2,3,4,ax2);
cla;
title('相机坐标系');
axis equal;
% xlim([-50,50]);
% ylim([0,100]);
hold on;

if isempty(pic_red_point)

else
    plot(pic_red_point(:,1),0,'or');
end
if isempty(pic_blue_point)

else
    plot(pic_blue_point(:,1),0,'ob');
end

if isempty(pic_red_point)
    red_down_point = [];
else
%     red_down_point = zeros(length(pic_red_point(:,1)),3);
    red_down_point = [];
    bolder_x = nan;    
    for i=1:length(pic_red_point(:,1))
%         disp(["red",pic_red_point(i,2)]);
        barricade_shape_ = scale_list(barricade_shape,pic_red_point(i,2))+[pic_red_point(i,1),0];
        a1= barricade_shape_(2,1);% 锥桶底部中心坐标x
        a2= barricade_shape_(2,2);% 锥桶底部中心坐标y
        a3 = barricade_shape_(4,2);% 锥桶顶部坐标y
        
        if isnan(bolder_x)
            bolder_x = a1;
        elseif a1<bolder_x
            break;
        end
        red_down_point = cat(1,red_down_point,[a1,a2,a3]);
        plot(barricade_shape_(:,1),barricade_shape_(:,2),'-r');
    end
    plot(red_down_point(:,1),red_down_point(:,2),'--c');
end

if isempty(pic_blue_point)
    blue_down_point = [];
else
%     blue_down_point = zeros(length(pic_blue_point(:,1)),3);
    blue_down_point = [];
    bolder_x = nan;
    for i=1:length(pic_blue_point(:,1))
%         disp(["blue",pic_blue_point(i,2)]);
        barricade_shape_ = scale_list(barricade_shape,pic_blue_point(i,2))+[pic_blue_point(i,1),0];
        a1= barricade_shape_(2,1);
        a2= barricade_shape_(2,2);
        a3 = barricade_shape_(4,2);        
        if isnan(bolder_x)
            bolder_x = a1;
        elseif bolder_x<a1
            break;
        end
        blue_down_point = cat(1,blue_down_point,[a1,a2,a3]);
        plot(barricade_shape_(:,1),barricade_shape_(:,2),'-b');
    end
    plot(blue_down_point(:,1),blue_down_point(:,2),'--c');
end

% quiver(0,-1,0,1,2);% 箭头
hold off;

disp(["拍照耗时",toc]);

%% 子函数
function list_out = scale_list(list,scale)
% 等比例放大缩小矩阵
% list--输入的nx2矩阵
% scale--缩放倍率
list_out = list * [scale 0;0 scale];
end
end