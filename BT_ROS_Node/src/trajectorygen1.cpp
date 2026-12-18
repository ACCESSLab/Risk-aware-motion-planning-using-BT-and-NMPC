/**
 * @Created By: Negasa Yahi
 * @class trajectorygen1Action
 * @brief Action server for trajectory generation.
 *
 * Listens to "conflictTime_notify". Once the value reaches 200, it publishes "start"
 * on "traject_end" and marks the goal as succeeded.
 */

#include <ros/ros.h>
#include <std_msgs/String.h>
#include <std_msgs/Int16.h>
#include <actionlib/server/simple_action_server.h>
#include <BT_ROS_Node/trajectorygen1Action.h>
#include <string>

class trajectorygen1Action
{
public:
    explicit trajectorygen1Action(const std::string& name)
        : as_(nh_, name, false), action_name_(name)
    {
        ROS_INFO("trajectorygen1 Server started");

        as_.registerGoalCallback(boost::bind(&trajectorygen1Action::goalCB, this));
        as_.registerPreemptCallback(boost::bind(&trajectorygen1Action::preemptCB, this));

        conflictTimeSub_ = nh_.subscribe("conflictTime_notify", 10, &trajectorygen1Action::conflictTimeCallback, this);

        // Latched publisher (the original passed `this` as the latch argument, which evaluates to true)
        trajectEndPub_ = nh_.advertise<std_msgs::String>("traject_end", 10, true);

        as_.start();
    }

    void goalCB()
    {
        as_.acceptNewGoal();
        ROS_INFO("Goal received");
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

        feedback_.states1 = msg.data;
        as_.publishFeedback(feedback_);

        if (feedback_.states1 >= 200)
        {
            std_msgs::String initiate;
            initiate.data = "start";
            trajectEndPub_.publish(initiate);

            result_.id1 = "Trajectory has been generated successfully!";
            ROS_INFO("%s: Succeeded", action_name_.c_str());
            as_.setSucceeded(result_);
        }
    }

private:
    ros::NodeHandle nh_;
    actionlib::SimpleActionServer<BT_ROS_Node::trajectorygen1Action> as_;
    std::string action_name_;
    BT_ROS_Node::trajectorygen1Feedback feedback_;
    BT_ROS_Node::trajectorygen1Result result_;
    ros::Subscriber conflictTimeSub_;
    ros::Publisher trajectEndPub_;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "trajectorygen1");
    trajectorygen1Action server(ros::this_node::getName());
    ros::spin();
    return 0;
}