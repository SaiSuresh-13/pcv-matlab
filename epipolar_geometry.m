clc;
close all;
clear all;

Img1=imread("img1.jpg");
Img_2=imread("img2.jpg");
p1=selecting_points(Img1);
p2=selecting_points(Img_2);
T1=conditioning_matrix(p1);
T2=conditioning_matrix(p2);
condi_p1=T1*p1;
condi_p2=T2*p2;
A=designing_matrix(condi_p1,condi_p2);
F=fundamental_matrix(A,T1,T2)
l1=epipolar_lines1(F,p1);
l2=epipolar_lines2(F,p2);
disp("Error");
e=error(p2,l1,l2);

%ploting epipolar lines
figure;
imshow(Img1);
for i=1:8
    hline(l2(:,i));
end
figure;
imshow(Img_2);
for i=1:8
    hline(l1(:,i));
end

function [point]= selecting_points(pic)
imshow(pic);
[x,y] = ginput(8);
for i=1:8
    point(1,i)=x(i);
    point(2,i)=y(i);
    point(3,i)=1;
end
end

function [condi_mat]=conditioning_matrix(point)

 cp=[0; 0];   
 for i=1:8
        cp(1,1)=cp(1,1)+point(1,i);
        cp(2,1)=cp(2,1)+point(2,i);
end
cp(1,1)=cp(1,1)/8;
cp(2,1)=cp(2,1)/8;

%scaling
m=[0; 0];
for i=1:8
    point(1:2,i)=point(1:2,i)-cp(1:2,1);
    m(1,1)=m(1,1)+abs(point(1,i));
    m(2,1)=m(2,1)+abs(point(2,i));
end
m(1,1)=m(1,1)/8;
m(2,1)=m(2,1)/8;

condi_mat=[1/m(1,1) 0 -cp(1,1)/m(1,1); 0 1/m(2,1) -cp(2,1)/m(2,1); 0 0 1];
end

%design matrix
function [d]=designing_matrix(p1,p2)
d=zeros(8,9);
for i=1:8
d(i,1)=p1(1,i)*p2(1,i);
d(i,2)=p1(2,i)*p2(1,i);
d(i,3)=p2(1,i);
d(i,4)=p1(1,i)*p2(2,i);
d(i,5)=p1(2,i)*p2(2,i);
d(i,6)=p2(2,i);
d(i,7)=p1(1,i);
d(i,8)=p1(2,i);
d(i,9)=1;
end
end

%fundamental matrix
function [fun_mat]= fundamental_matrix(dm,t1,t2)
[~,~,V]=svd(dm);
f=V(:,end);
fun_mat(1,1:3)=f(1:3,1);
fun_mat(2,1:3)=f(4:6,1);
fun_mat(3,1:3)=f(7:9,1);
fun_mat=(t2')*(fun_mat)*(t1);
fun_mat=fun_mat/fun_mat(3,3);
%enforcing the singularity constraint
[U1,D1,V1]=svd(fun_mat);
D1(end,end)=0;
fun_mat=U1 * D1 * V1';
end

function [l] = epipolar_lines1(f,p1)
for i=1:8
l(:,i)=f*p1(:,i);
end
end
function [l] = epipolar_lines2(f,p2)
for i=1:8
l(:,i)=f'*p2(:,i);
end
end

function e=error(p2,l1,l2)
e=0;
for i=1:8
    e=e+((p2(:,i)'*l1(:,i)).^2)/((l1(1,i).^2)+(l1(2,i).^2)+(l2(1,i).^2)+(l2(2,i).^2));
end
e=e/8
end

function hline(l, varargin)                       
if abs(l(1)) < abs(l(2))                                  
    xlim = get(get(gcf, 'CurrentAxes'), 'Xlim');  
    x1 = cross(l, [1; 0; -xlim(1)]);
    x2 = cross(l, [1; 0; -xlim(2)]);
else                                                       
    ylim = get(get(gcf, 'CurrentAxes'), 'Ylim');
    x1 = cross(l, [0; 1; -ylim(1)]);
    x2 = cross(l, [0; 1; -ylim(2)]);
end
x1 = x1 / x1(3);
x2 = x2 / x2(3);
line([x1(1) x2(1)], [x1(2) x2(2)], varargin{:});
end
