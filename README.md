# 4-DOF Robotic Arm (ROS 2 Jazzy & Gazebo Sim)

- Packages: arm_description, arm_control, arm_pick_and_place
- Links: base 0.08m, L1 0.12m, L2 0.15m, L3 0.09m, EE 0.06m
- Controllers: arm_controller (/arm_controller/joint_trajectory) & joint_state_broadcaster (/joint_states)
- Serial: 115200 baud on /dev/ttyUSB0, format deg1,deg2,deg3,deg4\n (0..180)
- Pins: D3=joint1, D5=joint2, D6=joint3, D9=joint4, external 5V-6V + common GND
- Run:
  ros2 launch arm_control sim_arm.launch.py
  ros2 launch arm_pick_and_place pick_and_place.launch.py
  ros2 run arm_pick_and_place pick_and_place_client.py
