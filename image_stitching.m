close all
clear all
%reading images
img_1 = imread("pic1.jpg");
img_2 = imread("pic2.jpg");
img_3 = imread("pic3.jpg");
% Resize images to a smaller size Reduce by half
img_1 = imresize(img_1, 0.5);  
img_2 = imresize(img_2, 0.5);
img_3 = imresize(img_3, 0.5);
coordinate_points_on_img_1=selecting_points(img_1);
coordinate_points_on_img_2=selecting_points(img_2);
I1_2=calc(coordinate_points_on_img_1,coordinate_points_on_img_2);
patched_imgs_1_2=geokor(I1_2,img_1,img_2);
figure;
imshow(patched_imgs_1_2);
coordinate_point_on_imgs_3=selecting_points(img_3);
coordinate_point_on_imgs_1_2=selecting_points(patched_imgs_1_2);
I1_2_3=calc(coordinate_point_on_imgs_3,coordinate_point_on_imgs_1_2);
patch1_2_3=geokor(I1_2_3,img_3,patched_imgs_1_2);
figure;
imshow(patch1_2_3);

function [final]= calc(point1,point2)
centroid_of_img1=centroid(point1);
centroid_of_img2=centroid(point2);
mean_1=mean_points(point1,centroid_of_img1);
mean_2=mean_points(point2,centroid_of_img2);
points1=converting_homogeneous_coordinates(point1);
points2=converting_homogeneous_coordinates(point2);
t_1=cal_transformation_matrix(mean_1,centroid_of_img1);
t_2=cal_transformation_matrix(mean_2,centroid_of_img2);
point11=t_1*points1;
point22=t_2*points2;
des_mat=designing_matrix(point11,point22);
H=reshaping_matrix(des_mat);
final=revese_conditionings(t_2,H,t_1);
end
%selecting points on images
function [points]= selecting_points(pic_1)
imshow(pic_1);
[x,y]=ginput(4);
for i = 1:length(x)
    points(1,i) = x(i);
    points(2,i) = y(i);
 end   
end
%finding centroid
function [center_point] = centroid(points)
center_point=[0;0];
for i=1:length(points)
    center_point(1,1) = center_point(1,1) + points(1,i);
    center_point(2,1) = center_point(2,1) + points(2,i);
end
center_point(1,1)=center_point(1,1)/length(points);
center_point(2,1)=center_point(2,1)/length(points);
end
%finding mean of point
function [mean] = mean_points(point,cent)
mean=[0;0];
for i=1:length(point)
    point(1:2,i)=point(1:2,i)-cent(1:2,1);
mean(1,1) = mean(1,1)+abs(point(1,i));
mean(2,1) = mean(2,1)+abs(point(2,i));
end
mean(1,1)=mean(1,1)/length(point);
mean(2,1)=mean(2,1)/length(point);
end
%creating transformation matrix
function [trans] = cal_transformation_matrix(mean,centroid)
scale=[1/mean(1,1) 0 0; 0 1/mean(2,1) 0; 0 0 1];
cent=[1 0 -centroid(1,1); 0 1 -centroid(2,1); 0 0 1];
trans=scale*cent;
end
%converting point to Homogeneous coordinates
function [point]=converting_homogeneous_coordinates(point)
for i=1:length(point)
    point(3,i)=1;
end
end
%creating designing matrix
function [des_mat] = designing_matrix(point1,point2)
des_mat=zeros(2*length(point1),9);
j=1;
for i=1:length(point1)
a=point1(:,i);
u1 = point2(1,i);
v1 = point2(2,i);
w1 = point2(3,i);
des_mat(j,1:3) =-w1*a;
des_mat(j,7:9)=u1*a;
des_mat(j+1,4:6)=-w1*a;
des_mat(j+1,7:9)=v1*a;
j=j+2;
end
end
%finding reshape matri using svd
function [H]=reshaping_matrix(D)
[U,S,V]=svd(D);
h=V(:,end);
H(1,1:3)=h(1:3,1);
H(2,1:3)=h(4:6,1);
H(3,1:3)=h(7:9,1);
end
%revese conditioning
function [H]=revese_conditionings(nm,h,om)
H=inv(nm)*h*om;
H=H/H(3,3);
end
