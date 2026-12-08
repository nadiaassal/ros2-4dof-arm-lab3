# 4-DOF Robotic Arm (ROS 2 Jazzy & Gazebo Sim)

## Link Dimensions (Lab 3 Specs)
- Base: 7.1 cm (0.071 m) | L1: 10 cm (0.10 m) | L2: 12.8 cm (0.128 m) | L3: 7 cm (0.07 m) | EE: 11 cm (0.11 m)

## Run Commands
- Simulation: `ros2 launch arm_control sim_arm.launch.py`
- Action Server: `ros2 launch arm_pick_and_place pick_and_place.launch.py`
- CLI Goal: `ros2 action send_goal /pick_and_place arm_pick_and_place/action/PickAndPlace "{pick_pose: {position: {x: 0.14, y: 0.0, z: 0.14}, orientation: {w: 1.0}}, drop_pose: {position: {x: 0.11, y: 0.07, z: 0.14}, orientation: {w: 1.0}}}" --feedback`

## Bonus: DH Parameters & IK Derivation
- **DH chain:** T_total = T01 * T12 * T23 * T34 * T4E with d1 = h_base + L1 (0.171 m), alpha2 = pi/2, a3 = L2 (0.128 m), a4 = L3 (0.070 m), aE = L_ee (0.110 m).
- **FK:** Extracts (x, y, z) from T_total[0:3, 3] using `/joint_states` for feedback distance (mm) and arrival check.
- **IK:** q1 = atan2(y, x); wrist target (rw, zw) at pitch phi; rejects unreachable goals when d > L2 + L3 or d < |L2 - L3| (ABORTED, success=false); solves q3 via law of cosines, then q2 and q4.
