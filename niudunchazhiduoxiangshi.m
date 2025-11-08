function y = niudunchazhiduoxiangshi(points,x)
% 牛顿插值多项式
% points--点列表

% points = [0.40 0.41075;0.55 0.57815;0.65 0.69675;0.80 0.88811;0.90 1.02652];
L = length(points(:,1));
n = L-1;
xishu = zeros(1,n);
l=points(:,2);
while n>0
    for i=1:n
        l(i)=(l(i)-l(i+1))/(points(i,1)-points(i+L-n,1));
    end
    disp(l(1:n));
    xishu(L-n)=l(1);
    n = n-1;
end
disp(xishu);
% x =0.596;
y = points(1,2);
for i=1:length(xishu(1,:))
    disp(y);
    y_ = xishu(i);
    for j=1:i
        y_ = y_ * (x - points(j,1));
    end
    y = y + y_;
end

% hold on;
% plot(points(:,1),points(:,2),'ok');
% plot(x,y,'oc');
% hold off;