import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from common_interfaces_merlab.srv import SendJointTrajectoryPoint
from common_interfaces_merlab.srv import SendJointTrajectory
from common_interfaces_merlab.srv import SendPose
from trajectory_msgs.msg import JointTrajectoryPoint
from geometry_msgs.msg import Pose


class SimpleTaskManager(rclpy.node.Node):
    def __init__(self):
        super().__init__("send_pose_test")
        self.cli_move_single_pose = self.create_client(SendJointTrajectoryPoint, 'move_traj_single_point')
        while not self.cli_move_single_pose.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')

        self.cli_move_multi_pose = self.create_client(SendJointTrajectory, 'move_traj_multi_point')
        while not self.cli_move_multi_pose.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')

        self.cli_cartersian_pose = self.create_client(SendPose, 'cartesian_ref')
        while not self.cli_move_multi_pose.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')

        self.get_logger().info('Service Active. Initiating')
        self.req_traj_multi_point = SendJointTrajectory.Request()
        self.req_traj_point = SendJointTrajectoryPoint.Request()
        self.req_pose_ref = SendPose.Request()

    def sendTrajSinglePoint(self, goal_pose,time_from_start=4):
        self.req_traj_point.goal_point.positions = goal_pose
        self.req_traj_point.goal_point.time_from_start = Duration(sec=time_from_start,nanosec=0)
        return self.cli_move_single_pose.call_async(self.req_traj_point)
    
    def sendPose(self, goal_pose):
        self.req_pose_ref.pose = goal_pose
        return self.cli_cartersian_pose.call_async(self.req_pose_ref)

    def sendTrajMultiPoint(self, traj_points,time_from_start=4):
        #self.req_traj_multi_point.goal_points.points = [[0.0,0.0,0.0,0.0,0.0,0.0],[0.0,0.0,0.0,0.0,0.0,0.0]]
        
        for x in range(len(traj_points)):
            one_point = JointTrajectoryPoint()
            one_point.positions = traj_points[x]
            one_point.time_from_start = Duration(sec=time_from_start[x],nanosec=0) 
            #one_point.positions = traj_points[x]
            self.req_traj_multi_point.goal_points.points.append(one_point)

        #for x in range(len(traj_points)):
        #    self.req_traj_multi_point.goal_points.points[x].positions = traj_points[x]
        #    self.req_traj_multi_point.goal_points.points[x].time_from_start = Duration(sec=time_from_start,nanosec=0)
        return self.cli_move_multi_pose.call_async(self.req_traj_multi_point)


        
def main():
    rclpy.init()

    task_manager = SimpleTaskManager()
    future = task_manager.sendTrajSinglePoint([-1.64,-1.673,-2.98,-1.365,1.603,0.0],time_from_start=6)
    #future2 = task_manager.sendTrajMultiPoint([[0.0,0.0,0.0,0.0,0.0,0.0],[0.5,0.5,0.0,0.0,0.0,0.0],[0.0,0.0,0.0,0.0,0.0,0.0]],time_from_start=[3,6,9])
    #future2 = task_manager.sendTrajMultiPoint([[1.0,0.0,0.0,0.0,0.0,0.0],[0.0,0.0,0.0,0.0,0.0,0.0],[0.0,-0.5,0.0,0.0,0.0,0.0]],time_from_start=[3,6,9])
    w = Pose()
    w.position.x = 0.2
    w.position.y = 0.0
    w.position.z = 0.8
    w.orientation.x = -0.333
    w.orientation.y = 0.624
    w.orientation.z = -0.241
    w.orientation.w = 0.665
    #future2 = task_manager.sendPose(w)
    rclpy.spin_once(task_manager)
    #if future.done():
    #   #Get response
    #    response = future.result()
    #    if response.success == True:
    #        print('Successful operation')



    if future.done():
       #Get response
        response2 = future.result()
        if response2.success == True:
            print('Successful operation for multi point traj')

    task_manager.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
