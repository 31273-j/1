"""在 Gazebo 容器中只采样虚拟机体，避免逐帧传输整座树林的模型列表。"""
import rospy
from gazebo_msgs.srv import GetModelState
from geometry_msgs.msg import PoseStamped


if __name__ == "__main__":
    rospy.init_node("takeoff_body_truth")
    pub = rospy.Publisher("/sim/body_truth", PoseStamped, queue_size=4)
    service = "/gazebo/get_model_state"
    rospy.wait_for_service(service)
    query = rospy.ServiceProxy(service, GetModelState)
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        state = query("tree_gm_quad", "world")
        if state.success and state.header.stamp != rospy.Time():
            # 用 Gazebo 对应这次采样的仿真时间，与相机、IMU 的采集时间对齐。
            state.header.frame_id = "world"
            pub.publish(PoseStamped(header=state.header, pose=state.pose))
        rate.sleep()
