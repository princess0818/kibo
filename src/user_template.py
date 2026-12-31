#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""Kibo-RPC 7 • Int-Ball2 初賽。ROS 只初始化一次。"""
import os
import sys
import threading

import actionlib
import rospy
from platform_msgs.msg import UserLogic
from platform_msgs.srv import StopProcessingUserNode, StopProcessingUserNodeResponse
from krpc_ib2_msgs.srv import MissionStart, MissionFinished, CheckPoints
from krpc_ib2_msgs.msg import CheckpointPassedAction
from ib2_msgs.msg import CtlCommandAction

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from krpc_strategy import Mission

COURSE = 'regular'


class UserTemplate:
    def __init__(self):
        rospy.init_node('krpc_user')
        self.__guard = threading.Lock()
        self.__started = False
        self.__command = actionlib.SimpleActionClient('/ctl/command', CtlCommandAction)
        self.__checkpoint_client = actionlib.SimpleActionClient('/event/checkpoint_passed', CheckpointPassedAction)
        self.__mission_start = rospy.ServiceProxy('/event/mission_start', MissionStart)
        self.__mission_finished = rospy.ServiceProxy('/event/mission_finished', MissionFinished)
        self.__checkpoints = rospy.ServiceProxy('/mission/get_checkpoints', CheckPoints)

        self.mission = Mission(COURSE, self.__command, self.__checkpoint_client,
                               self.__mission_start, self.__mission_finished, self.__checkpoints)
        self.__subscriber_start = rospy.Subscriber('/ib2_user/start', UserLogic, self.__callback_start)  # DO NOT REMOVE THIS LINE
        self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing)  # DO NOT REMOVE THIS LINE
        rospy.on_shutdown(self.mission.stop)
        rospy.set_param('/ib2_user/ready', True)  # DO NOT REMOVE THIS LINE

    def __callback_start(self, msg):
        with self.__guard:
            if self.__started:
                rospy.logwarn('Ignoring repeated start event')
                return
            self.__started = True
        self.__run_user_flow(msg)

    def __run_user_flow(self, msg):
        # USER EDIT AREA
        try:
            self.mission.run()
        except Exception as exc:
            rospy.logerr('Mission interrupted: %s', exc)
            self.mission.stop()

    def __stop_processing(self, request):
        try:
            ok = self.mission.stop()
        except Exception as exc:
            rospy.logerr('Stop failed: %s', exc)
            ok = False
        response = StopProcessingUserNodeResponse
        return response(result=response.SUCCESS if ok else response.ERROR)

    def run(self):
        rospy.spin()


if __name__ == '__main__':
    UserTemplate().run()
