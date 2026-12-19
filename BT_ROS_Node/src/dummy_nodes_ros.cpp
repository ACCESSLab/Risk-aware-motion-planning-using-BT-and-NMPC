#include "dummy_nodes_ros.h"

// Lets the nodes be loaded as a BehaviorTree.CPP plugin at run-time
BT_REGISTER_NODES(factory)
{
    DummyNodes_ros::RegisterNodes(factory);
}

namespace DummyNodes_ros
{
namespace
{
void printBlock(const char* text)
{
    std::cout << " " << std::endl << text << std::endl << " " << std::endl;
}

// Shared body of every action node: wait for the server, check the port,
// send the goal, block until the result arrives, then report SUCCESS
template <class Client, class Goal, class Flag>
BT::NodeStatus runAction(BT::TreeNode& node, Client& ac, const Goal& goal, const Flag& aborted, const char* done_msg)
{
    ac.waitForServer();  // waits indefinitely

    int val;
    if (!node.getInput<int>("goalpostion", val))
    {
        throw BT::RuntimeError("missing required input goalpostion");
    }

    ac.sendGoal(goal);
    ros::Time start_time = ros::Time::now();
    while (!aborted && !ac.waitForResult(ros::Duration(0.02)))
    {
        // poll until the action finishes
    }

    ros::Duration elapsed_time = ros::Time::now() - start_time;
    ROS_INFO("Action completed successfully. Elapsed time: %f seconds", elapsed_time.toSec());
    printBlock(done_msg);
    return BT::NodeStatus::SUCCESS;
}

// Shared body of every condition node: SUCCESS when the flag is 1
template <class Flag>
BT::NodeStatus checkFlag(const Flag& flag, const char* success_msg, const char* failure_msg)
{
    if (flag == 1)
    {
        printBlock(success_msg);
        return BT::NodeStatus::SUCCESS;
    }
    printBlock(failure_msg);
    return BT::NodeStatus::FAILURE;
}
}  // namespace

// ---------------- Action nodes ----------------

BT::NodeStatus findreturnwaypoint::tick()
{
    BT_ROS_Node::findreturnwaypointGoal goal;
    goal.detected = 1;
    return runAction(*this, ac, goal, aborted, "The return waypoint is calculated");
}

BT::NodeStatus findnextwaypoint::tick()
{
    BT_ROS_Node::findnextwaypointGoal goal;
    goal.remainwypt = 1;
    return runAction(*this, ac, goal, aborted, "The next waypoint of UAV is found");
}

BT::NodeStatus TurnLeft_LOC_I::tick()
{
    BT_ROS_Node::TurnLeft_LOC_IGoal goal;
    goal.loc1 = 1;
    return runAction(*this, ac, goal, aborted, "The left turn direction selected");
}

BT::NodeStatus trajectorygen1::tick()
{
    BT_ROS_Node::trajectorygen1Goal goal;
    goal.start1 = 1;
    return runAction(*this, ac, goal, aborted, "trajectory generated from NMPC");
}

BT::NodeStatus SaySomething::tick()
{
    auto msg = getInput<std::string>("message");
    if (!msg)
    {
        throw BT::RuntimeError("missing required input [message]: ", msg.error());
    }
    std::cout << "Robot says: " << msg.value() << std::endl;
    return BT::NodeStatus::SUCCESS;
}

// ---------------- Condition nodes ----------------

BT::NodeStatus Returnwpt_identified()
{
    return checkFlag(TurnTime_calculated, "[Return waypoint is found]", "[finding return waypoint]");
}

BT::NodeStatus nextwpt_idnfd1()
{
    return checkFlag(nextwaypointidentified, "[The start waypoint is identified.]",
                     "[Receiving the start waypoint]");
}


BT::NodeStatus LOC_ICollisionfree()
{
    return checkFlag(LOC_ICollisionfreepath, "[The path has no conflict.]", "[The path has conflict]");
}

BT::NodeStatus rank_0()
{
    return checkFlag(rank0, "[The path has no conflict.]", "[The path has conflict]");
}

BT::NodeStatus rank_1()
{
    return checkFlag(rank1, "[The path has no conflict.]", "[The path has conflict]");
}


BT::NodeStatus minSep()
{
    return checkFlag(smincondition, "[There is no separation loss.]", "[There is separation loss.]");
}

}  // namespace DummyNodes_ros