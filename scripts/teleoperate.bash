# No cameras here: teleoperation does not use the image, and waiting for a frame
# in get_observation() costs up to ~33 ms per cycle. Use the record script for datasets.
lerobot-teleoperate \
  --robot.type=lerobot_robot_ur \
  --teleop.type=lerobot_teleoperator_teachbot \
  --display_data=false \
  --fps=30 \
  --robot.ros2_interface.sim=true
