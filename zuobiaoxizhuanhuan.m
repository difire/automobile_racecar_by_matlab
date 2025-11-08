function zuobiaoxizhuanhuan(Xw,Yw,Zw,theta)
% 坐标系转换

% 世界坐标系-相机坐标系
% 旋转矩阵R
Rx = [
    1 0 0;
    0 cos(theta) sin(theta);
    0 -sin(theta) cos(theta);
];

Ry = [
    cos(theta) 0 -sin(theta);
    0 1 0;
    sin(theta) 0 cos(theta);
];

Rz = [
    cos(theta) sin(theta) 0;
    -sin(theta) cos(theta) 0;
    0 0 1;
];

R = Rx*Ry*Rz;
% 平移矢量t
t = [0,0,0]';
XYZc = R*[Xw;Yw;Zw]+t;
Xc=XYZc(1);
Yc=XYZc(2);
Zc=XYZc(3);


% 相机坐标系-图像坐标系
% 相机内参数矩阵K
f = 37.524;%焦距
x0=0;
y0=0;

K = [
    f 0 x0;
    0 f y0;
    0 0 1
];
xy = [K,zeros(3,1)]*[Xc,Yc,Zc]'/Zc;
x=xy(1);
y=xy(2);

% 图像坐标系-像素坐标系
% 感光区的物理尺寸，dx宽,dy高
dx=10;
dy=10;
uv1 = [1/dx 0 u0;0 1/dy 1;0 0 1]*[x,y,1]';
u=uv1(1);
v=uv1(2);

% 总结
K1 = [
    fx 0 u0 0;
    0 fy v0 0;
    0 0 1 0
];%相机内参矩阵
K2 = [
    R,t;
    zeros(1,3),1
];%相机外参矩阵
uv1 = (1/Zc) * K1 * K2 * [Xw,Yw,Zw,1]';

u=uv1(1);
v=uv1(2);

% 相机标定就是为了求相机内参矩阵和外参矩阵。



