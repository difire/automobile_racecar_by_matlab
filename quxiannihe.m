function [a,b] = quxiannihe(points)
% 一次方程曲线拟合y=a+bx，获取拟合曲线的系数

x = points(:,1);
y = points(:,2);

fai0 = ones(size(x));

fai1 = x;

% G矩阵
fai_00 = sum(fai0);
fai_01 = sum((fai0.*fai1));
fai_10 = fai_01;
fai_11 = sum(fai1.*fai1);
G = [fai_00 fai_01;fai_10 fai_11];

fai_0f = sum((fai0.*y));
fai_1f = sum((fai1.*y));

Y = [fai_0f fai_1f]';
% 求解拟合曲线方程系数
X = G\Y;

a = X(1);
b = X(2);
