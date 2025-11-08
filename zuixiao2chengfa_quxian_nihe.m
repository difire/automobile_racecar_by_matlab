function zuixiao2chengfa_quxian_nihe(points)
% 最小二乘法曲线拟合，一次函数拟合
% points--点列表

L = length(points(:,1));
n = L-1;
xishu = zeros(1,n);
while n>0
    l=zeros(1,n);
    for i=1:n
        l(i)=(sorted_red_ob(i,2)-sorted_red_ob(i+1,2))/sorted_red_ob(i,1)-sorted_red_ob(i+L-n,1);
    end
    xishu(L-n)=l(1);
    n = n-1;
end



