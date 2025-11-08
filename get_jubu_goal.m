function center_point=get_jubu_goal(red_ob,blue_ob)
% 根据障碍物坐标和机器人自身坐标，计算出合适的局部目标点
% red_ob--红色锥桶坐标列表
% blue_ob--蓝色锥桶坐标列表
% start_point--机器人自身坐标，默认在原点[0 0]

% red_distances = pdist2(red_ob(:,1),red_ob(:,2));
% blue_distances = pdist2(blue_ob(:,1),blue_ob(:,2));
% 
% % 对距离进行排序，并获取排序后的索引  
% [sortedDistances, sortedIndices] = sort(red_distances);
% 
% sorted_red_ob = red_ob;
% for i=1:length(red_distances)
%     sorted_red_ob(i,:) = red_ob(sortedIndices(i),:);
% end
% 
% [sortedDistances, sortedIndices] = sort(blue_distances);
% 
% sorted_blue_ob = blue_ob;
% for i=1:length(blue_distances)
%     sorted_blue_ob(i,:) = blue_ob(sortedIndices(i),:);
% end
% 
% % if abs
% 
% % center_point1 = mean([start_point;red_ob;blue_ob]);
% % 牛顿差值
% 

if isempty(red_ob)

else
%     red_ob = sort(red_ob,3,"descend");
%     disp(red_ob);
%     red_ob = red_ob(:,1:2);
end

if isempty(blue_ob)

else
%     blue_ob = sort(blue_ob,3,"descend");
%     disp(blue_ob);
%     blue_ob = blue_ob(:,1:2);
end



% 方法一
center_point = function1(red_ob,blue_ob);
disp("局部目标点");
disp(center_point);


function center_point = function1(red_ob,blue_ob)
% 
center_point = [];
if isempty([red_ob;blue_ob])
    
elseif isempty(red_ob)
    center_point = dengbiansanjiaoqing_qiu_zhongxin(blue_ob,pi/3);
elseif isempty(blue_ob)
    center_point = dengbiansanjiaoqing_qiu_zhongxin(red_ob,-pi/3);
else
    center_point = [0 0];
    for i=1:length(red_ob(:,1))
        for j=1:length(blue_ob(:,1))
            center_point = cat(1,center_point,mean([red_ob(i,:);blue_ob(j,:)]));
        end
    end
    [a,b] = quxiannihe(center_point);
%     B = zeros(center_point,1);
%     B(:,1) = b;
%     center_point = cat(2,center_point,B);
%     center_point = mean([red_ob;blue_ob]);
    theta = atan(b);
    if theta<0
        theta = theta+pi;
    end
    d___ = 10;
    quiver(0,0,d___*cos(theta),d___*sin(theta),d___);% 箭头
    theta = theta - pi/2;
    center_point(:,3)=theta;

end

function center_point = dengbiansanjiaoqing_qiu_zhongxin(ob_list,angle)
% 当只出现一种颜色的锥桶时，采用等边三角形的中心作为局部目标点选取的依据
% 锥桶障碍物坐标，起点坐标，等边三角形边长，三角形朝向角
if isempty(ob_list)
    return
end
D = pdist2(ob_list,[0 0]);
[B,I] = sort(D,1,"ascend");
disp("排列前");
disp(ob_list);
ob_list = ob_list(I,:);
disp(ob_list);
disp("排列后");
% x0 = start_point(1,1);
% y0 = start_point(1,2);
x0 = 0;
y0 = 0;
center_point = [];
theta_list = [];
for i=1:length(ob_list(:,1))
    i_x = ob_list(i,1);
    i_y = ob_list(i,2);
    A = [
        x0 y0;
        i_x-x0 i_y-y0;
    ];
    B = [
        cos(angle) sin(angle);
        -sin(angle) cos(angle);
    ];
    C = A * B;
    thirdpoint_x = C(2,1) + x0;
    thirdpoint_y = C(2,2) + y0;
    plot(thirdpoint_x,thirdpoint_y,'xk');
%     斜率夹角theta 0-pi
    theta = atan((thirdpoint_y-y0)/(thirdpoint_x-x0));
    if theta<0
        theta = theta+pi;
    end
    theta = theta - pi/2;
    theta_list = cat(1,theta_list,theta);
    center_point = cat(2,center_point,[x0 y0;i_x i_y;thirdpoint_x thirdpoint_y]);
%     center_point = cat(1,center_point,[thirdpoint_x,thirdpoint_y]);
    x0 = i_x;
    y0 = i_y;
end

% disp(center_point);
mean_points = mean(center_point);
% disp(center_point);
% 转成nx2的点坐标列表,等边三角形的中心点
% center_point = reshape(mean_points,[2,length(mean_points(1,:))/2])';
% disp(center_point);

% 顶点
dingdian_points = center_point(3,:);

% 中心点与顶点的中点
zhongdian = mean(cat(1,mean_points,dingdian_points));
center_point = reshape(zhongdian,[2,length(zhongdian(1,:))/2])';
center_point(:,3) = theta_list;
disp(center_point);


