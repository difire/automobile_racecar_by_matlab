function main_camera_loop()
% 主循环

global current_point ROW COL Map robot ax1 ax2 ax3 ax4 ax5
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
time0 = -robot.predict_time/2;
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

    [red_ba,blue_ba] = scan_ob(Map,current_point);

    hold off;
    

    v = current_point(4);
    w = current_point(5);

    if (time-time0)>(robot.predict_time/1.5)
        time0 = time;
        [red_down_point,blue_down_point]=open_virtual_camera(red_ba,blue_ba,current_point);
        subplot(2,3,5,ax3);
        title('俯视图');
    %     xlim([-400,400]);
    %     ylim([0,500]);
        axis equal;
        cla;
        hold on;
        [fushi_red,fushi_blue]=fushitu(red_down_point,blue_down_point);
        center_point = get_jubu_goal(fushi_red,fushi_blue);
        disp("---")
        plot(center_point(:,1),center_point(:,2),'oc');
    
        tic;
        [v,w,trajectory] = racecar_DWA(fushi_red,fushi_blue,current_point,center_point);
        current_point = motion(current_point,v,w,robot.dt);
        globaltrajectory = cat(1,globaltrajectory,current_point);
        globalv = cat(1,globalv,v);
        globalw = cat(1,globalw,w);
        disp(["DWA耗时：",toc]);
        plot(trajectory(:,1),trajectory(:,2),'Color','red','LineStyle','-');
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
    time = time + robot.dt;
    pause(robot.dt);
%     pause(0.01);

%     if time/30>robot.dt
%         break;
%     end

end
end
% 子函数
function end_point = motion(start_point,v,w,dt)
% 移动更新点坐标
end_point = start_point;
end_point(3) = w*dt + start_point(3);
end_point(1) = end_point(1)+v*dt*cos(end_point(3));
end_point(2) = end_point(2)+v*dt*sin(end_point(3));
end_point(4) = v;
end_point(5) = w;
end