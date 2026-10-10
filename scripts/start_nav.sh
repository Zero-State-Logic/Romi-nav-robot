#!/bin/bash
SESSION=nav
tmux kill-session -t $SESSION 2>/dev/null

ROSENV="source /opt/ros/humble/setup.bash && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && export CYCLONEDDS_URI=file:///home/mas/cyclonedds.xml && export ROS_DOMAIN_ID=0"

tmux new-session -d -s $SESSION -n joystick
tmux send-keys -t $SESSION:joystick "$ROSENV && sudo chmod 666 /dev/ttyACM0 && python3 ~/romi_ws/src/Romi-nav-robot/joy_serial.py" C-m

tmux new-window -t $SESSION -n planner
tmux send-keys -t $SESSION:planner "$ROSENV && source ~/romi_ws/install/setup.bash && ros2 launch romi_nav planner_only.launch.py" C-m

tmux new-window -t $SESSION -n rviz
tmux send-keys -t $SESSION:rviz "$ROSENV && rviz2" C-m

tmux new-window -t $SESSION -n rec
tmux send-keys -t $SESSION:rec "sleep 3 && $ROSENV && source ~/romi_ws/install/setup.bash && ros2 run romi_nav recommendation_node" C-m

tmux new-window -t $SESSION -n dot
tmux send-keys -t $SESSION:dot "$ROSENV && python3 ~/romi_ws/src/Romi-nav-robot/position_marker.py" C-m

tmux new-window -t $SESSION -n manual
tmux send-keys -t $SESSION:manual "$ROSENV" C-m

tmux select-window -t $SESSION:rec
echo "Started tmux session 'nav' with windows: joystick, planner, rviz, rec, dot, manual"
echo "Attach:  tmux attach -t nav"
echo "Switch:  Ctrl+b then 0/1/2/3/4/5  (0=joystick 1=planner 2=rviz 3=rec 4=dot 5=manual)"
echo "Detach:  Ctrl+b then d   (leaves everything running in background)"
echo ""
echo "NOTE: joystick (0) and manual (5) both publish to /cmd_vel - don't run"
echo "      joy_serial.py while also using manual_step.py, they will fight"
echo "      each other. Window 5 just sits at a ready shell; start"
echo "      manual_step.py there yourself when you want to use it, after"
echo "      stopping joystick (Ctrl+b 0, then Ctrl+C) if it's running."
