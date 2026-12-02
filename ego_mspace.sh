#!/bin/bash

source /opt/ros/noetic/setup.bash
# 第一个：录制脚本
gnome-terminal -- bash -c '"./topiclist_whitelist.sh"; exec bash' &
sleep 3
# 第二个：启动脚本
gnome-terminal -- bash -c '"./ego_fastlio2_one_livox.sh"; exec bash' &