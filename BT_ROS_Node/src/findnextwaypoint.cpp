#include <ros/ros.h>
#include <std_msgs/Int16.h>
#include <actionlib/server/simple_action_server.h>
#include <BT_ROS_Node/findnextwaypointAction.h>
#include <BT_ROS_Node/trajectInitiate.h>
#include <BT_ROS_Node/misc.h>
#include <cmath>
#include <iostream>
#include <string>

namespace
{
const double TAKE_OFF_TIME    = 149;   // s, (1220 - 100) m / climb speed
const double COMPUTATION_TIME = 2;     // s
const double ALTITUDE         = 1220;  // m
const double CRUISE_SPEED     = 55;    // m/s
}

class findnextwaypointAction
{
public:
    explicit findnextwaypointAction(const std::string& name)
        : as_(nh_, name, false), action_name_(name)
    {
        ROS_INFO("The next waypoint server started");

        as_.registerGoalCallback(boost::bind(&findnextwaypointAction::goalCB, this));
        as_.registerPreemptCallback(boost::bind(&findnextwaypointAction::preemptCB, this));

        // Conflict detection time from AgentFly
        conflictTimeSub_ = nh_.subscribe("conflictTime_notify", 10, &findnextwaypointAction::conflictTimeCallback, this);

        // Latched publishers (the original passed `this` as the latch argument, which evaluates to true)
        uav5TrajPub_ = nh_.advertise<BT_ROS_Node::trajectInitiate>("start_traject",  10, true);
        uav1TrajPub_ = nh_.advertise<BT_ROS_Node::trajectInitiate>("start_traject3", 10, true);

        as_.start();
    }

    void goalCB()
    {
        ROS_INFO("Goal received");
        as_.acceptNewGoal();
    }

    void preemptCB()
    {
        ROS_INFO("%s: Preempted", action_name_.c_str());
        as_.setPreempted();
    }

    void conflictTimeCallback(const std_msgs::Int16& msg)
    {
        if (!as_.isActive())
            return;

        detection_time_ = msg.data;
        feedback_.current = msg.data;
        as_.publishFeedback(feedback_);

        if (feedback_.current >= 150)
        {
            // UAV5 (UAV3 alternative: end 33.778946, -84.522994; reference 33.8760019, -84.3020306)
            planTrajectory(33.8760019, -84.3020306, 33.8825, -84.4358333, uav5TrajPub_, "UAV5");
        }
        else if (feedback_.current >= 50)
        {
            // UAV1
            planTrajectory(33.8096694, -84.39515, 33.778946, -84.522994, uav1TrajPub_, "UAV1");
        }

        std::cout << " The start waypoint is:" << lat_start_ << "," << lon_start_ << "," << alt_start_ << std::endl;
    }

private:
    // Compute the start waypoint, publish it, and finish the action
    void planTrajectory(double lat_ref, double lon_ref, double latitude, double longitude,
                        ros::Publisher& pub, const char* uav)
    {
        calculateStartWaypoint(lat_ref, lon_ref, latitude, longitude);

        BT_ROS_Node::trajectInitiate traject;
        traject.lt = lat_start_;
        traject.ln = lon_start_;
        pub.publish(traject);

        result_.result = feedback_.current;
        ROS_INFO("nextwaypoint is found for %s", uav);
        ROS_INFO("%s: Succeeded", action_name_.c_str());
        as_.setSucceeded(result_);
    }

    // Interpolate along the path in ~100 m steps and pick the first point the UAV
    // reaches after the detection time (adjusted for computation and take-off time)
    void calculateStartWaypoint(double lat_ref, double lon_ref, double latitude, double longitude)
    {
        double distance = misc::countHorizontalDistanceTo(lon_ref, lat_ref, longitude, latitude, ALTITUDE);
        int number_of_intervals = static_cast<int>(std::floor(distance / 100));

        double lat_step_deg    = (latitude - lat_ref) / number_of_intervals;
        double lon_step_deg    = (longitude - lon_ref) / number_of_intervals;
        double step_time_s     = (distance / number_of_intervals) / CRUISE_SPEED;
        double target_time_s   = detection_time_ + (COMPUTATION_TIME - TAKE_OFF_TIME);

        ros::Duration elapsed;
        for (int i = 1; i <= number_of_intervals; i++)
        {
            elapsed += ros::Duration(step_time_s);
            if (elapsed >= ros::Duration(target_time_s))
            {
                std::cout << " The time to reach the waypoint is:" << elapsed << std::endl;
                lat_start_ = lat_ref + lat_step_deg * i;
                lon_start_ = lon_ref + lon_step_deg * i;
                alt_start_ = ALTITUDE;
                break;
            }
        }

        std::cout << "The total time to fly is: " << elapsed
                  << ", The detection time is: " << target_time_s << std::endl;
    }

    ros::NodeHandle nh_;
    actionlib::SimpleActionServer<BT_ROS_Node::findnextwaypointAction> as_;
    std::string action_name_;
    BT_ROS_Node::findnextwaypointFeedback feedback_;
    BT_ROS_Node::findnextwaypointResult result_;

    ros::Subscriber conflictTimeSub_;
    ros::Publisher uav5TrajPub_;
    ros::Publisher uav1TrajPub_;

    int detection_time_ = 0;
    double lat_start_ = 0, lon_start_ = 0, alt_start_ = 0;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "findnextwaypoint");
    findnextwaypointAction server(ros::this_node::getName());
    ros::spin();
    return 0;
}