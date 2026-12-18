/**
 * @Created by: Negasa Yahi
 * @class TurnLeft_LOC_IAction
 * @brief Action server that selects a left turn for loss-of-separation (LOC I).
 *
 * Listens to "aircraft_conflict". Once the conflict time reaches TURN_TRIGGER_TIME,
 * it publishes -1 (left) on "direction" and marks the goal as succeeded.
 */

#include <ros/ros.h>
#include <std_msgs/Int16.h>
#include <actionlib/server/simple_action_server.h>
#include <BT_ROS_Node/AircraftConflict.h>
#include <BT_ROS_Node/TurnLeft_LOC_IAction.h>
#include <string>

namespace
{
const double TURN_TRIGGER_TIME = 1543834842;  // Unix time (2018-12-03 11:00:42 UTC)
const int    TURN_LEFT         = -1;
}

class TurnLeft_LOC_IAction
{
public:
    explicit TurnLeft_LOC_IAction(const std::string& name)
        : as_(nh_, name, false), action_name_(name)
    {
        ROS_INFO("TurnLeft_LOC_I server started");

        as_.registerGoalCallback(boost::bind(&TurnLeft_LOC_IAction::goalCB, this));
        as_.registerPreemptCallback(boost::bind(&TurnLeft_LOC_IAction::preemptCB, this));

        conflictSub_  = nh_.subscribe("aircraft_conflict", 0, &TurnLeft_LOC_IAction::conflictCB, this);
        directionPub_ = nh_.advertise<std_msgs::Int16>("direction", 10);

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

    void conflictCB(const BT_ROS_Node::AircraftConflict& msg)
    {
        if (!as_.isActive())
            return;

        float h_time = float(msg.time.sec) + float(msg.time.nsec) * 1e-9;
        feedback_.loc1cur = h_time;
        as_.publishFeedback(feedback_);

        if (feedback_.loc1cur >= TURN_TRIGGER_TIME)
        {
            std_msgs::Int16 direction;
            direction.data = TURN_LEFT;
            directionPub_.publish(direction);

            result_.loc1last = h_time;
            ROS_INFO("The left turn direction selected");
            ROS_INFO("%s: Succeeded", action_name_.c_str());
            as_.setSucceeded(result_);
        }
    }

private:
    ros::NodeHandle nh_;
    actionlib::SimpleActionServer<BT_ROS_Node::TurnLeft_LOC_IAction> as_;
    std::string action_name_;
    BT_ROS_Node::TurnLeft_LOC_IFeedback feedback_;
    BT_ROS_Node::TurnLeft_LOC_IResult result_;
    ros::Subscriber conflictSub_;
    ros::Publisher directionPub_;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "TurnLeft_LOC_I");
    TurnLeft_LOC_IAction server(ros::this_node::getName());
    ros::spin();
    return 0;
}