function outpoints=myDBSCAN(points,R,minpoints)
% dbscan聚类算法
if isempty(points)
    return
end
len_p = length(points(:,1));
for i=1:len_p
    i_point = points(i,:);
    
    if i==1
        other_points = points(i+1:len_p,:);        
    elseif i==len_p
        other_points = points(1:i-1,:);
    else
        other_points1 = points(1:i-1,:);
        other_points2 = points(i+1:len_p,:);
        other_points = cat(1,other_points1,other_points2);
    end
    D = pdist2(other_points(:,1)-i_point(1),other_points(:,1)-i_point(2));
    close_D = D(D<R);
    if length(close_D(:,1))<minpoints
        continue
    end


end