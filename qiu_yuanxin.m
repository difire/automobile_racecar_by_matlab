function yuanxin = qiu_yuanxin(p1,p2)
% 三点确定一个圆，已知圆过原点，且另两点坐标已知，求圆心
% p1: 第一个点
% p2: 第二个点

% (x-a)^2 + (y-b)^2 = r^2
% a^2 + b^2 = r^2   %过原点（0,0）

% A = [
%     2*x1   2*y1;
%     2*x2   2*y2
%     ] 
% X = [
%     a;
%     b
%     ]   
% C = [
%     x1^2+y1^2;
%     x2^2+y2^2
%     ]
% 
% A * X = C
% X=inv(A)*C

x1 = p1(1,1);
y1 = p1(1,2);
x2 = p2(1,1);
y2 = p2(1,2);
A = [2*x1 2*y1;2*x2 2*y2];
C = [x1^2+y1^2;x2^2+y2^2];
% X=inv(A)*C;
X = A\C;
yuanxin = X';   % 转置
disp(yuanxin);
end
