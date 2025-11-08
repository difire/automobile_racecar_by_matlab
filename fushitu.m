function [fushi_red,fushi_blue] = fushitu(red_down_point,blue_down_point)
% 绘制俯视图，并计算选择局部目标点
% 红色锥桶的底部中心坐标
% 蓝色锥桶的底部中心坐标
% ----
% 转换后直角坐标系的红蓝锥桶坐标点列表，可能为空,每个点坐标[x,y]

F = 37.524;
car_height = 30;
zhuitong_H = 63;
zhuitong_W = 28;

%% 相机坐标系--》俯视图
% subplot(2,2,4);
% title('俯视图');
% xlim([-200,200]);
% ylim([0,300]);
% axis equal;
% hold on;
% disp('red_down_point');
% disp(length(red_down_point));
% disp(red_down_point);
% disp('blue_down_point');
% disp(length(blue_down_point));
% disp(blue_down_point);
% disp('--');
fushi_red=[];
fushi_blue=[];
if isempty(red_down_point)
    
else
    for i = 1:length(red_down_point(:,1))
        y__ = red_down_point(i,3)-red_down_point(i,2);
        scale__ = abs(zhuitong_H/y__);
        x_actual = red_down_point(i,1) * scale__;
        d__ =F * scale__;% F * car_height / y__;
        y_actual = sqrt(d__*d__ - x_actual*x_actual);
        fushi_red = cat(1,fushi_red,[x_actual,y_actual,d__]);
%         plot(x_actual,y_actual,'or');
    %     disp(["red",y__,scale__,x_actual,d__,y_actual]);
    end
%     fushi_red = sort(fushi_red,3,"ascend");
    fushi_red = fushi_red(:,1:2);
    plot(fushi_red(:,1),fushi_red(:,2),'or');
end

if isempty(blue_down_point)
    
else
    for i = 1:length(blue_down_point(:,1))
        y__ = blue_down_point(i,3)-blue_down_point(i,2);
        scale__ = abs(zhuitong_H/y__);
        x_actual = blue_down_point(i,1) * scale__;
        d__ =F * scale__;% F * car_height / y__;
        y_actual = sqrt(d__*d__ - x_actual*x_actual);
        fushi_blue = cat(1,fushi_blue,[x_actual,y_actual,d__]);
%         plot(x_actual,y_actual,'ob');
    %     disp(["blue",y__,scale__,x_actual,d__,y_actual]);
    end
%     fushi_blue = sort(fushi_blue,3,"ascend");
    fushi_blue = fushi_blue(:,1:2);
    plot(fushi_blue(:,1),fushi_blue(:,2),'ob');
end

% if isempty(pic_red_point)
% else
%     plot(pic_red_point(:,3),pic_red_point(:,4),'or');
% end
% 
% if isempty(pic_blue_point)
% else
%     plot(pic_blue_point(:,3),pic_blue_point(:,4),'ob');
% end
% quiver(0,0,0,1,car_height,'filled','Color','k','LineWidth',2);% 箭头

% center_point1 = get_jubu_goal(pic_red_point(:,3:4),pic_blue_point(:,3:4),[0,0]);
% plot(center_point1(1),center_point1(2),'og');



end