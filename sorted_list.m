function sorted_list_out = sorted_list(points,yuandian)
% 根据点到原点的距离，进行排序

D = pdist2(points,yuandian);   % 距离
[B,I] = sort(D,1,"ascend"); % 排序
sorted_list_out = points(I,:);
if length(sorted_list_out(:,1))>3
    sorted_list_out = sorted_list_out(1:3,:);
    disp("取最近的三个点");
end
end