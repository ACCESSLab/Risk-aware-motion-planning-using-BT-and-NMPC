#include <ros/ros.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Quaternion.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <tf2/LinearMath/Quaternion.h>
#include <cmath>

class Controller {
private:
    mavros_msgs::State state;
    geometry_msgs::PoseStamped sp;
    geometry_msgs::Point local_pos;
    int counter;
    double waypointsx[5];
    double waypointsy[5];

public:
    Controller() {
        state = mavros_msgs::State();
        sp = geometry_msgs::PoseStamped();
        double yaw_degrees = 0;  // North
        double yaw = M_PI * yaw_degrees / 180.0;
        tf::Quaternion quaternion;
        quaternion.setRPY(0, 0, yaw);
        tf::quaternionTFToMsg(quaternion, sp.pose.orientation);
        local_pos = geometry_msgs::Point();
        counter = 0;
        double waypointsx_init[5] = {0, 5, 10, 0, 0};
        double waypointsy_init[5] = {0, 5, 0, 10, 0};
        std::copy(std::begin(waypointsx_init), std::end(waypointsx_init), std::begin(waypointsx));
        std::copy(std::begin(waypointsy_init), std::end(waypointsy_init), std::begin(waypointsy));
    }

    void setArm() {
        ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
        mavros_msgs::CommandBool srv;
        srv.request.value = true;
        if (arming_client.call(srv) && srv.response.success) {
            ROS_INFO("Vehicle armed");
        } else {
            ROS_ERROR("Failed to arm vehicle");
        }
    }

    void setDisarm() {
        ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
        mavros_msgs::CommandBool srv;
        srv.request.value = false;
        if (arming_client.call(srv) && srv.response.success) {
            ROS_INFO("Vehicle disarmed");
        } else {
            ROS_ERROR("Failed to disarm vehicle");
        }
    }

    void setOffboardMode() {
        ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");
        mavros_msgs::SetMode srv_set_mode;
        srv_set_mode.request.custom_mode = "OFFBOARD";
        if (set_mode_client.call(srv_set_mode) && srv_set_mode.response.mode_sent) {
            ROS_INFO("Offboard mode activated");
        } else {
            ROS_ERROR("Failed to activate offboard mode");
        }
    }

    void posCb(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        local_pos.x = msg->pose.position.x;
        local_pos.y = msg->pose.position.y;
        local_pos.z = msg->pose.position.z;
    }

    void stateCb(const mavros_msgs::State::ConstPtr& msg) {
        state = *msg;
    }

    void updateSp() {
        sp.pose.position.x = waypointsx[counter];
        sp.pose.position.y = waypointsy[counter];
        if (std::abs(local_pos.x - sp.pose.position.x) < 1.5 &&
            std::abs(local_pos.y - sp.pose.position.y) < 1.5) {
            counter++;
            ROS_INFO_STREAM(counter);
        }
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "rover_node");
    ros::NodeHandle nh;

    Controller rover;

    ros::Rate rate(20.0);

    ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 10, &Controller::stateCb, &rover);
    ros::Subscriber pos_sub = nh.subscribe<geometry_msgs::PoseStamped>("mavros/local_position/pose", 10, &Controller::posCb, &rover);

    ros::Publisher sp_pub = nh.advertise<geometry_msgs::PoseStamped>("mavros/setpoint_position/local", 1);

    while (ros::ok() && !rover.state.armed) {
        rover.setArm();
        ros::spinOnce();
        rate.sleep();
    }

    for (int k = 0; k < 10; k++) {
        sp_pub.publish(rover.sp);
        ros::spinOnce();
        rate.sleep();
    }

    rover.setOffboardMode();

    while (ros::ok()) {
        if (rover.counter < 4) {
            rover.updateSp();
        } else {
            rover.setDisarm();
        }
        sp_pub.publish(rover.sp);
        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}

