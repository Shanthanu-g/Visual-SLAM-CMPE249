# Proposal feasibility review

The original course proposal included an AI-assisted feasibility review. Its main scope decision was to use stereo ORB-SLAM3 on KITTI and CARLA and reserve most of the evaluation time for closed-loop driving.

KITTI provides real road images and reference poses for checking calibration, trajectory error and tracking availability. CARLA adds a second question: when the estimator is wrong, where does the car actually go? Its ground-truth pose lets us run and score the same controller with either pose source.

The main implementation risks were building the C++ dependencies, getting the stereo and vehicle frames aligned, and separating controller limits from localization failures. We check the coordinate transforms, run a ground-truth control for each setting, and keep failed drives in the results. The four-turn pilot illustrates the need for a control: the ground-truth car also departed the lane at a later bend.

The project evaluates existing algorithms on one desktop. DPVO would add a learned comparison. LiDAR fusion, embedded deployment, ROS integration and dense reconstruction were outside the implementation scope.
