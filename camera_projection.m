close all
clear all
%physical points
physcial_points_3D=[55 55 0 1; 65 65 0 1; 35 0 35 1; 50 0 50 1 ;0 70 70 1;0 40 40 1]';
%reading 2d points
pic=imread("object.JPG");
imshow(pic);
title("Select the six marked points ");
[x,y]=ginput(6);
for i = 1:6
    obj_points_2D(1,i) = x(i);
    obj_points_2D(2,i) = y(i);
    obj_points_2D(3,i) = 1;
 end   
%normalizing
trnsmat_3d=normalizing_points_3d(physcial_points_3D);
trnsmat_2d=normalizing_points_2d(obj_points_2D);
for i=1:6
normalized_3d(:,i)=trnsmat_3d*physcial_points_3D(:,i);
normalized_2d(:,i)=trnsmat_2d*obj_points_2D(:,i);
end
A=design_matrix(normalized_2d,normalized_3d);
disp("Projection matrix")
P=projection_matrix(A,trnsmat_2d,trnsmat_3d)
%Finding rotation matrix(R) and calibration matrix(K)
M=P(:,1:3);
lamda=1/norm(M(3,:));
if det(M)<0
    lamda=-lamda;
end
m=lamda*M;
%Q,R decomposition
[Q,R]=qr(inv(m));
K=inv(R);
R=inv(Q);
 if(K(1,1)<0)
    K(:,1) = K(:,1)*(-1);
    R(1,:) = R(1,:)*(-1);
 end
   if(K(2,2)<0)
    K(:,2) = K(:,2)*(-1);
    R(2,:) = R(2,:)*(-1);
   end
  if(K(3,3)<0)
    K(:,3) = K(:,3)*(-1);
    R(3,:) = R(3,:)*(-1);
  end
%% interpretation of projection matrix  
disp("3D orientations:") 
disp("Rotation matrix");
disp(R);
%% Interior orientation from calibration matrix(K)
disp("Intrinsic orientation")
Focal_length=K(1,1)
Principle_point=[K(1,3); K(2,3)]
Aspect_ratio=K(2,2)/Focal_length
%% finding condition matrix 2d
function [cond_mat_2d] = normalizing_points_2d(point2d)
center_point=[0;0];
for i=1:length(point2d)
    center_point(1,1) = center_point(1,1) + (point2d(1,i));
    center_point(2,1) = center_point(2,1) + (point2d(2,i));
end
center_point(1,1)=center_point(1,1)/length(point2d);
center_point(2,1)=center_point(2,1)/length(point2d);
mean1=[0;0];
for i=1:6
    point2d(1:2,i)=point2d(1:2,i)-center_point(1:2,1);
mean1(1,1) = mean1(1,1)+abs(point2d(1,i));
mean1(2,1) = mean1(2,1)+abs(point2d(2,i));
end
mean1(1,1)=mean1(1,1)/length(point2d);
mean1(2,1)=mean1(2,1)/length(point2d);
cond_mat_2d=[1/mean1(1,1) 0 -center_point(1,1)/mean1(1,1);0 1/mean1(2,1) -center_point(2,1)/mean1(2,1); 0 0 1];
end
%% finding condition matrix 3d
function [condi_mtrx_3d] = normalizing_points_3d(point3d)
center_point=[0;0;0];
for i=1:length(point3d)
    center_point(1,1) = center_point(1,1) + (point3d(1,i));
    center_point(2,1) = center_point(2,1) + (point3d(2,i));
    center_point(3,1) = center_point(3,1) + (point3d(3,i));
end
center_point(1,1)=center_point(1,1)/length(point3d);
center_point(2,1)=center_point(2,1)/length(point3d);
center_point(3,1)=center_point(3,1)/length(point3d);
mean2=[0;0;0];
for i=1:6
    point3d(1:3,i)=point3d(1:3,i)-center_point(1:3,1);
mean2(1,1) = mean2(1,1)+abs(point3d(1,i));
mean2(2,1) = mean2(2,1)+abs(point3d(2,i));
mean2(3,1) = mean2(3,1)+abs(point3d(3,i));
end
mean2(1,1)=mean2(1,1)/length(point3d);
mean2(2,1)=mean2(2,1)/length(point3d);
mean2(3,1)=mean2(3,1)/length(point3d);
condi_mtrx_3d=[1/mean2(1,1) 0 0 -center_point(1,1)/mean2(1,1);
    0 1/mean2(2,1) 0 -center_point(2,1)/mean2(2,1);
    0 0 1/mean2(3,1) -center_point(3,1)/mean2(3,1);
    0 0 0 1];
end
%% creating design matrix
function [dsin_mtrx] = design_matrix(points2d,points3d)
dsin_mtrx=zeros(12,12);
j=1;
for i=1:6
dsin_mtrx(j,1:4)=-points2d(3,i)*points3d(:,i);
dsin_mtrx(j,9:12)=points2d(1,i)*points3d(:,i);
dsin_mtrx(j+1,5:8)=-points2d(3,i)*points3d(:,i);
dsin_mtrx(j+1,9:12)=points2d(2,i)*points3d(:,i);
j=j+2;
end
end
%% function for projection matrix
function [proj_mtrx]=projection_matrix(d,c_2d,c_3d)
[U,S,V]=svd(d);
p(1,1:4)=V(1:4,end);
p(2,1:4)=V(5:8,end);
p(3,1:4)=V(9:12,end);
%reverse condition
pm=(inv(c_2d))*p*c_3d;
%normalization for decomposition
proj_mtrx=pm/pm(3,4);
end

