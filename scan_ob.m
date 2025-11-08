function [red_ba,blue_ba] = scan_ob(Map,current_point)
% 扫描锥桶，模拟一线激光雷达，为模拟单目相机、显示摄像头画面做准备
% red_ba:[角度rad,距离cm]
% blue_ba:[角度rad,距离cm]
global robot
[ROW,COL] = size(Map);

tic;

distance = robot.distance;
% 观测步长,cm
deta_d = robot.deta_d;

% 观测角度列表
scan0_degree_list = -robot.scan_limit_sita:robot.scan_deta:robot.scan_limit_sita;
% disp(camera_degree_list);


% 小车当前角度，
current_sita = current_point(1,3);

% 要观测的角度列表
scan_degree_list = scan0_degree_list + current_sita;
% disp(scan_degree_list);
%% 开始扫描
red_ba=[];
blue_ba=[];
x=current_point(1,1);
y=current_point(1,2);
min_angle = scan_degree_list(1,1);
max_angle = scan_degree_list(1,length(scan_degree_list));
vir_box = [0,0;
    distance*cos(min_angle),distance*sin(min_angle);
    distance*cos(max_angle),distance*sin(max_angle);
    0,0];
plot(vir_box(:,1)+x,vir_box(:,2)+y,'-c');
% disp('开始扫描');
for i=1:length(scan_degree_list)
%     disp(i);
    for d_=deta_d:deta_d:distance
        x_=int16(x+d_*cos(scan_degree_list(1,i)));
        y_=int16(y+d_*sin(scan_degree_list(1,i)));
        if x_<1||y_<1||x_>COL||y_>ROW
%             disp([x_,y_]);
%             plot([x,x_],[y,y_],'-g');
            break
        end
        if Map(y_,x_)==1
%             red_ba=cat(1,red_ba,[roundn(scan_degree_list(1,i),-1),d_]);
            red_ba=cat(1,red_ba,[scan_degree_list(1,i),d_]);
            plot([x,x_],[y,y_],'-g');
            break
        elseif Map(y_,x_)==2
%             blue_ba=cat(1,blue_ba,[roundn(scan_degree_list(1,i),-1),d_]);
            blue_ba=cat(1,blue_ba,[scan_degree_list(1,i),d_]);
            plot([x,x_],[y,y_],'-g');
            break
        elseif d_==300
%             plot([x,x_],[y,y_],'-g');
        end
    end
end
%% 聚类
if isempty(red_ba)
else
    [idx,isnoise]=DBSCAN1([red_ba(:,2).*cos(red_ba(:,1)),red_ba(:,2).*sin(red_ba(:,1))],20,1);
%     disp(idx);
    new_pic_points=[];
    for i_idx=1:max(idx)
        same_class = red_ba(idx==i_idx,:);
%         disp(same_class);
        if length(same_class(:,1))>1
            same_class = mean(same_class);
        end
%         disp(i_idx);
%         disp(same_class);
        new_pic_points = cat(1,new_pic_points,same_class);
    end
    % disp('11111111111');
    % disp([red_ba;new_pic_points]);
    red_ba = new_pic_points;
%     red_ba = sort(new_pic_points,2,"ascend");
end

if isempty(blue_ba)
else
    [idx,isnoise]=DBSCAN1([blue_ba(:,2).*cos(blue_ba(:,1)),blue_ba(:,2).*sin(blue_ba(:,1))],20,1);
%     disp(idx);
    new_pic_points=[];
    for i_idx=1:max(idx)
        same_class = blue_ba(idx==i_idx,:);
%         disp(same_class);
        if length(same_class(:,1))>1
            same_class = mean(same_class);
        end
%         disp(i_idx);
%         disp(same_class);
        new_pic_points = cat(1,new_pic_points,same_class);
    end
    % disp('11111111111');
    % disp([blue_ba;new_pic_points]);
    blue_ba = new_pic_points;
%     blue_ba = sort(new_pic_points,2,"ascend");
end

% disp(red_ba);
% disp("----")
% disp(blue_ba);
% disp('------------');