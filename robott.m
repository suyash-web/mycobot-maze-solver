 robot = importrobot('tocheck.urdf');
 robot.DataFormat = 'struct'; 
config = homeConfiguration(robot);
config(1).JointPosition = deg2rad(-130);
config(2).JointPosition = deg2rad(5);
config(3).JointPosition = deg2rad(0);
config(4).JointPosition = deg2rad(12);
config(5).JointPosition = deg2rad(-21.0);
config(6).JointPosition = deg2rad(0);

 show(robot,config, 'Visuals', 'on', 'Collisions', 'off');
 % smimport("tocheck.urdf")