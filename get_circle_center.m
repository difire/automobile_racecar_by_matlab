function center = get_circle_center(p1,p2,p3)
% 根据三个圆上点坐标，计算圆心坐标
% p1: 第一个点[x,y]
% p2: 第二个点[x,y]
% p3: 第三个点[x,y]

x1 = p1(1);
y1 = p1(2);
x2 = p2(1);
y2 = p2(2);
x3 = p3(1);
y3 = p3(2);
% 计算外接圆圆心坐标  
den = 2 * (x1*(y2 - y3) + x2*(y3 - y1) + x3*(y1 - y2));  
  
if den == 0
%     error('The points are collinear, no unique circle exists.');
    center = [];
else
    a = (x1^2 + y1^2)*(y2 - y3) + (x2^2 + y2^2)*(y3 - y1) + (x3^2 + y3^2)*(y1 - y2);  
    b = (x1^2 + y1^2)*(x3 - x2) + (x2^2 + y2^2)*(x1 - x3) + (x3^2 + y3^2)*(x2 - x1);  
    center = [(a/den), (b/den)];
end 