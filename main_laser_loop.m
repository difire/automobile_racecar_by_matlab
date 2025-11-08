function main_laser_loop()
% 主循环

global current_point ROW COL Map robot ax1 ax2 ax3 ax4 ax5
trajectory = current_point;
globaltrajectory = current_point;
globalv = current_point(4);
globalw = current_point(5);

figure("Name","RaceCar");
ax1 = subplot(2,1,1);
ax2 = subplot(2,3,4);
ax3 = subplot(2,3,5);
ax4 = subplot(4,3,9);
ax5 = subplot(4,3,12);
time = 0;
time0 = -robot.predict_time;
time_DWA = -robot.predict_time;
while time < 60
    % 绘图
%     figure(f1);
    subplot(2,1,1,ax1);
    axis equal;
    cla;
    hold on;
    xlim([-50 1750]);
    % ylim([-50 600]);
    draw_map(Map,ROW,COL);
    surround_pionts = draw_car(current_point(1,1),current_point(1,2),current_point(1,3));
    plot(surround_pionts(:,1),surround_pionts(:,2),'k');
%     轨迹
    plot(globaltrajectory(:,1),globaltrajectory(:,2),'Color','#666888','LineStyle','-');

    [red_ba_scan,blue_ba_scan] = scan_ob(Map,current_point);
%     disp("red_ba_scan:");
%     disp(red_ba_scan);
%     disp("blue_ba_scan:");
%     disp(blue_ba_scan);
    scan_points0 = cat(1,red_ba_scan,blue_ba_scan);
    scan_points0(:,1) = scan_points0(:,1) - current_point(1,3) + pi/2;
    scan_points = [];
    scan_points(:,1) = scan_points0(:,2).*cos(scan_points0(:,1));
    scan_points(:,2) = scan_points0(:,2).*sin(scan_points0(:,1));
    scan_points(:,3) = scan_points0(:,1);

    hold off;
    

    v = current_point(4);
    w = current_point(5);

    if (time-time0)>(robot.predict_time/2)
        time0 = time;
        subplot(2,3,4,ax2);
        xlim([-200,200]);
        ylim([0,200]);
        cla;
        title('二维激光点云平面图');
        axis equal;
        
        hold on;
%         激光雷达无法识别红蓝锥桶，故，合并红蓝锥桶的坐标列表。
%         scan_points = cat(1,red_ba,blue_ba);
%         点云中有干扰点（距离较远点，偏离车道点），需排除。
%         聚类，同侧锥桶最大间距130cm，过道间距150cm
        [idx,isnoise] = DBSCAN1(scan_points,130,2);
        disp(idx);
        classes_1 = [];
        classes_2 = [];
        if max(idx)>=2
            classes_1 = sorted_list(scan_points(idx==1,1:2),[0,0]);
            classes_2 = sorted_list(scan_points(idx==2,1:2),[0,0]);
%             classes_1 = scan_points(idx==1,1:2);
%             classes_2 = scan_points(idx==2,1:2);
        elseif max(idx)==1
            classes_1 = sorted_list(scan_points(idx==1,1:2),[0,0]);
%             classes_1 = scan_points(idx==1,1:2);
        end
        if ~isempty(classes_1) % length(classes_1(:,1))>1
            plot(classes_1(:,1),classes_1(:,2),'oc');
        end
        if ~isempty(classes_2) % length(classes_2(:,1))>1
            plot(classes_2(:,1),classes_2(:,2),'og');
        end


%         plot(scan_points(:,1),scan_points(:,2),'ok');
%         plot(red_ba(:,1),red_ba(:,2),'or');
%         plot(blue_ba(:,1),blue_ba(:,2),'ob');
        
    %     小车
        surround_pionts = draw_car(0,0,pi/2);
        plot(surround_pionts(:,1),surround_pionts(:,2),'b');

        

        
%         subplot(2,3,5,ax3);
%         title('局部路径规划');
%     %     xlim([-400,400]);
%     %     ylim([0,500]);
%         axis equal;
%         cla;
%         hold on;
        
        if isempty(classes_2)
            center_point = qiu_yuanxin(classes_1(1,:),classes_1(length(classes_1(:,1)),:));% 将圆心作为局部目标点
        else
            center_point = mean(cat(1,classes_1,classes_2,[0 0]));
        end
        x_ = center_point(1,1);% -current_point(1,1);
        y_ = center_point(1,2);% -current_point(1,2);
        if y_==0 && x_>0
            theta_1 = pi/2;
        elseif y_==0 && x_<=0
            theta_1 = -pi/2;
        else
            theta_1 = atan(y_/x_);
        end
        if theta_1<0
            theta_1 = theta_1+pi;
        end
    %     p__x = center_point(1,1);
    %     center_point(1,1)=center_point(1,2).*(-1);
    %     center_point(1,2)=p__x;
%         center_point(1,3)=(current_point(1,3)+theta_1)/2;
        center_point(1,3)=current_point(1,3)+theta_1;
        disp("---")
        
        plot(center_point(:,1),center_point(:,2),'xr');%绘制局部目标点
        hold off;


        %% 绘图
        subplot(2,3,5,ax3);
        title('局部路径规划');
        xlim([-200,200]);
        ylim([0,300]);
        axis equal;
        cla;
        hold on;
    
        tic;
        [v,w,trajectory] = racecar_DWA_laser(classes_1,classes_2,current_point,center_point);
%         if (time-time_DWA)>robot.predict_time/2
%             [v,w,trajectory] = racecar_DWA(classes_1,classes_2,current_point,center_point);
%             time_DWA = time;
%         end
        current_point = motion(current_point,v,w,robot.dt);
        globaltrajectory = cat(1,globaltrajectory,current_point);
        globalv = cat(1,globalv,v);
        globalw = cat(1,globalw,w);
        disp(["DWA耗时：",toc]);
        plot(trajectory(:,1),trajectory(:,2),'Color','red','LineStyle','-');

        plot(center_point(:,1),center_point(:,2),'xr');%绘制局部目标点
        hold off;
    
        subplot(4,3,9,ax4);
        cla;
        plot(globalv);
        ylabel("速度");
        xlabel("时间");
        subplot(4,3,12,ax5);
        cla;
        plot(globalw);
        ylabel("角速度");
        xlabel("时间");
    else
        current_point = motion(current_point,v,w,robot.dt);
        globaltrajectory = cat(1,globaltrajectory,current_point);
        globalv = cat(1,globalv,v);
        globalw = cat(1,globalw,w);
    end
%     break;
    time = time + robot.dt;
    pause(robot.dt);
%     pause(0.01);

%     if time/30>robot.dt
%         break;
%     end

end
end
%% 子函数
function end_point = motion(start_point,v,w,dt)
% 移动更新点坐标
end_point = start_point;
end_point(3) = w*dt + start_point(3);
end_point(1) = end_point(1)+v*dt*cos(end_point(3));
end_point(2) = end_point(2)+v*dt*sin(end_point(3));
end_point(4) = v;
end_point(5) = w;
end
function B = xuanzhuan_juzhen(A,theta)
% 旋转矩阵
% A: 原矩阵
% theta: 旋转角度rad
% B: 输出矩阵
C = [cos(theta) -sin(theta);
    sin(theta) cos(theta)];
B = A * C;
end