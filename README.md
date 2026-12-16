# Photogrammetric computer vision in MATLAB

**Authors**  
Chowdhari Sai Suresh and Devesh Thotakura  
Bauhaus-Universität Weimar · M.Sc. Digital Engineering

These scripts use point correspondences to align images, estimate camera projection and recover the geometry of a stereo pair. They are adapted from joint coursework. The course images and supplied warping routine are excluded.

## Running the scripts

Open MATLAB with Image Processing Toolbox and set the current folder to the extracted files. Supply your own images using the exact names below.

| Script | Inputs and workflow |
| --- | --- |
| [image_stitching.m](image_stitching.m) | Supply three overlapping images named `pic1.jpg`, `pic2.jpg`, `pic3.jpg`. Select four corresponding points in the same order for each pair. The two compositing steps require an external `geokor(H, f, g)` function on the MATLAB path. |
| [camera_projection.m](camera_projection.m) | Supply `object.JPG` and update the six 3D coordinates in the script to match your calibration object. Click the corresponding points in order. The script estimates a projection matrix and extracts calibration parameters. |
| [epipolar_geometry.m](epipolar_geometry.m) | Supply `img1.jpg` and `img2.jpg` of the same scene from different viewpoints. Select eight corresponding points in the same order. The script estimates a rank-two fundamental matrix, plots epipolar lines and prints a correspondence error. |

The original report and image datasets are kept separately. The scripts retain the original interactive workflow.
