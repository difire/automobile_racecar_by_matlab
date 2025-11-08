function surround_pionts = draw_car(x,y,rot)
% 绘制小车模型
% x--小车中心点横坐标
% y--小车中心点纵坐标
% rot--小车朝向与横坐标正方向的角度0-2pi
% 长度单位均为cm

if rot<0&&rot>2*pi
    error('rot必须在0-2pi之间');
end
% global car_length car_width car_height
car_length = 40;% 长
car_width = 30;% 宽
car_height = 20;% 高
obom_length = 10;% 里程计长度

% 旋转矩阵
A = [
    cos(rot),sin(rot);
    -sin(rot),cos(rot)
];

surround_pionts = [0 0;car_length/2 0;car_length/2 -car_width/2;-car_length/2 -car_width/2;-car_length/2 -1;-car_length/2-obom_length 0;-car_length/2 1;-car_length/2 car_width/2;car_length/2 car_width/2;car_length/2 0];
surround_pionts = surround_pionts*A;
surround_pionts = surround_pionts + [x y];
% Arrow = [0 0;car_length 0]*A + [x,y];

% % axis equal;
% % hold on;
% plot(surround_pionts(:,1),surround_pionts(:,2),'k');
% % quiver(Arrow(:,1),Arrow(:,2),car_length);
% % hold off;
