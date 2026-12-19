#ifndef SIMPLE_BT_NODES_H
#define SIMPLE_BT_NODES_H

#include <atomic>
#include <string>

#include <ros/ros.h>
#include <actionlib/client/simple_action_client.h>
#include "behaviortree_cpp_v3/behavior_tree.h"
#include "behaviortree_cpp_v3/bt_factory.h"

#include <BT_ROS_Node/findreturnwaypointAction.h>
#include <BT_ROS_Node/findnextwaypointAction.h>
#include <BT_ROS_Node/TurnLeft_LOC_IAction.h>
#include <BT_ROS_Node/trajectorygen1Action.h>

// Condition flags (1 = condition satisfied)
static int smincondition = 0;
static int TurnTime_calculated = 0;
static int nextwaypointidentified = 0;
static int LOC_ICollisionfreepath = 0;
static int conflictfreepath1 = 0;
static int conflictfreepath2 = 0;
static int conflictfreepath3 = 0;
static int rank0 = 1;
static int rank1 = 1;

namespace DummyNodes_ros
{

// ---------------- Base for BT nodes that call a ROS action server ----------------

template <class ActionSpec>
class ActionClientNode : public BT::AsyncActionNode
{
protected:
    actionlib::SimpleActionClient<ActionSpec> ac;
    std::atomic<bool> aborted{false};

public:
    ActionClientNode(const std::string& name, const BT::NodeConfiguration& config, const std::string& server)
        : BT::AsyncActionNode(name, config), ac(server, true)
    {
    }

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<int>("goalpostion")};
    }

    void halt() override
    {
        aborted = true;
    }
};

// ---------------- Action nodes ----------------

class findreturnwaypoint : public ActionClientNode<BT_ROS_Node::findreturnwaypointAction>
{
public:
    findreturnwaypoint(const std::string& name, const BT::NodeConfiguration& config)
        : ActionClientNode(name, config, "findreturnwaypoint") {}
    BT::NodeStatus tick() override;
};

class findnextwaypoint : public ActionClientNode<BT_ROS_Node::findnextwaypointAction>
{
public:
    findnextwaypoint(const std::string& name, const BT::NodeConfiguration& config)
        : ActionClientNode(name, config, "findnextwaypoint") {}
    BT::NodeStatus tick() override;
};

class TurnLeft_LOC_I : public ActionClientNode<BT_ROS_Node::TurnLeft_LOC_IAction>
{
public:
    TurnLeft_LOC_I(const std::string& name, const BT::NodeConfiguration& config)
        : ActionClientNode(name, config, "TurnLeft_LOC_I") {}
    BT::NodeStatus tick() override;
};

class trajectorygen1 : public ActionClientNode<BT_ROS_Node::trajectorygen1Action>
{
public:
    trajectorygen1(const std::string& name, const BT::NodeConfiguration& config)
        : ActionClientNode(name, config, "trajectorygen1") {}
    BT::NodeStatus tick() override;
};

class SaySomething : public BT::SyncActionNode
{
public:
    SaySomething(const std::string& name, const BT::NodeConfiguration& config)
        : BT::SyncActionNode(name, config) {}

    BT::NodeStatus tick() override;

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<std::string>("message")};
    }
};

// ---------------- Condition nodes ----------------

BT::NodeStatus Returnwpt_identified();
BT::NodeStatus nextwpt_idnfd1();
BT::NodeStatus rank_0();
BT::NodeStatus rank_1();
BT::NodeStatus LOC_ICollisionfree();
BT::NodeStatus minSep();

// ---------------- Registration (used when loaded as a plugin) ----------------

inline void RegisterNodes(BT::BehaviorTreeFactory& factory)
{
    factory.registerNodeType<findreturnwaypoint>("findreturnwaypoint");
    factory.registerNodeType<findnextwaypoint>("findnextwaypoint");
    factory.registerNodeType<TurnLeft_LOC_I>("TurnLeft_LOC_I");
    factory.registerNodeType<trajectorygen1>("trajectorygen1");
    factory.registerNodeType<SaySomething>("SaySomething");

    factory.registerSimpleCondition("Returnwpt_identified",    std::bind(Returnwpt_identified));
    factory.registerSimpleCondition("nextwpt_idnfd1",          std::bind(nextwpt_idnfd1));
    factory.registerSimpleCondition("LOC_ICollisionfree",      std::bind(LOC_ICollisionfree));
    factory.registerSimpleCondition("rank_0",                  std::bind(rank_0));
    factory.registerSimpleCondition("rank_1",                  std::bind(rank_1));
    factory.registerSimpleCondition("minSep",                  std::bind(minSep));
}

}  // namespace DummyNodes_ros

#endif  // SIMPLE_BT_NODES_H
