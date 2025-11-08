function [v,w,trajectory]=racecar_DWA_laser(red_ob,blue_ob,current_p,goal)
% 类似DWA算法，障碍物为图像中红蓝锥桶的坐标点，目标点为障碍物的中点，评价函数待定
% red_ob--视觉中红色锥桶坐标点
% blue_ob--视觉中蓝色锥桶坐标点
% current_point--小车当前点的位置速度信息
% ----
% u--执行的角速度
% v--执行的线速度
global robot
% g_x = goal(:,1)+current_point(2);
% g_y = goal(:,2)+current_point(1);
% goal(:,1) = g_y;
% goal(:,2) = g_x;
start_point = [0,0,pi/2,current_p(4),current_p(5)];
% 开始
oblist = cat(1,red_ob,blue_ob);
[V,W] = get_V_W(start_point(4),start_point(5),robot);
[v,w,trajectory] = scan_predict(start_point,V,W,robot,goal,oblist);

end
%% 子函数
function [V,W] = get_V_W(v,w,robot)
% 计算可行的速度和角速度范围
V_s = [robot.min_v,robot.max_v,-robot.max_w,robot.max_w];

V_d = [v-robot.max_a_v*robot.dt,v+robot.max_a_v*robot.dt,...
    w-robot.max_a_w*robot.dt,w+robot.max_a_w*robot.dt];

V_w = [max([V_s(1),V_d(1)]),min([V_s(2),V_d(2)]),max([V_s(3),V_d(3)]),min([V_s(4),V_d(4)])];

V = V_w(1,1:2);
W = V_w(1,3:4);
end

function [best_v,best_w,best_trajectory] = scan_predict(current_p,V,W,robot,goal,ob_list)
% 找出最优线速度和角速度
best_v = current_p(4);
best_w = current_p(5);
best_trajectory = [];
min_cost = inf;
deta_V = V(2)-V(1);
deta_W = W(2)-W(1);
for v_i=V(1):robot.dv:V(2)
    for w_i=W(1):robot.dw:W(2)
        trajectory = predict_trajectory(current_p,v_i,w_i,robot,ob_list);
        speed_cost = (v_i/deta_V) * (int8(w_i)/deta_W);   % 借鉴惯性力公式，线速度一样时，转角越大，角速度越大，越危险，代价越大，
%         if current_p(5)>(W(2)-(W(2)-W(1))/4) || current_p(5)<(W(1)+(W(2)-W(1))/4)
%             speed_cost = v_i/(V(2)-V(1));
%         else
%             speed_cost = (V(2) - v_i)/(V(2)-V(1));% 速度代价
%         end
        ob_cost = obstacle_cost(trajectory,ob_list,robot,current_p(4));
        goal_cost = to_goal_cost(trajectory, goal(:,1:2));
        angle_cost = to_angle_cost(trajectory,goal(:,3));
        sum_cost = robot.K_speed*speed_cost + robot.K_ob*ob_cost + robot.K_goal*goal_cost + robot.K_angle*angle_cost;
        if min_cost >= sum_cost
            min_cost = sum_cost;
            best_v = v_i;
            best_w = w_i;
            best_trajectory = trajectory;
        end
        plot(trajectory(:,1),trajectory(:,2),'Color','#eeeddd','LineStyle','-');
    end
end
end
function trajectory = predict_trajectory(start_point,v,w,robot,ob)
% 预测轨迹
trajectory = start_point;
time = 0;
while time <= robot.predict_time
    start_point = motion(start_point,v,w,robot.dt);
%     D = pdist2(start_point(1,1:2),ob);
%     min_d = min(D) - robot.radius;% 小车在预测点到障碍物的最小距离
%     if min_d<=0
%         break
%     end
    trajectory = cat(1,trajectory,start_point);
    time = time + robot.dt;

end
end
function end_point = motion(start_point,v,w,dt)
% 移动更新点坐标
end_point = start_point;
end_point(3) = w*dt + start_point(3);
end_point(1) = end_point(1)+v*dt*cos(end_point(3));
end_point(2) = end_point(2)+v*dt*sin(end_point(3));
end_point(4) = v;
end_point(5) = w;
end
 
function cost = to_goal_cost(trajectory, goal)
% 计算目标点代价
D = pdist2(goal,trajectory(:,1:2));
min_d = min((D'));
cost = sum(min_d);
end
function cost = obstacle_cost(trajectory,ob,robot,current_v)
% 计算障碍物代价
D = pdist2(trajectory(:,1:2),ob);
min_d = min(min(D)) - robot.radius;
if min_d <= (current_v*robot.dt)
    cost = inf;
else
    cost = 1/min_d;
end
end
function cost = to_angle_cost(trajectory,angle_list)
% 计算转角代价
len_tr = length(trajectory(:,1));
len_a = length(angle_list(:,1));

cost = sum((trajectory(len_tr-len_a+1:len_tr,3)-angle_list));
end
