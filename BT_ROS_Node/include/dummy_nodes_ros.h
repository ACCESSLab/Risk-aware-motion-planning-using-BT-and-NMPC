#ifndef SIMPLE_BT_NODES_H
#define SIMPLE_BT_NODES_H

#include "behaviortree_cpp_v3/behavior_tree.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include <ros/ros.h>
#include <actionlib/server/simple_action_server.h>
#include "std_msgs/Int32.h"
#include <actionlib/client/simple_action_client.h>
#include <actionlib/client/terminal_state.h>
#include <BT_ROS_Node/findreturnwaypointAction.h>
#include <BT_ROS_Node/findnextwaypointAction.h>
#include <BT_ROS_Node/findnextwaypoint2Action.h>
#include <BT_ROS_Node/findnextwaypoint3Action.h>
#include <BT_ROS_Node/TurnRight_LOC_IAction.h>
#include <BT_ROS_Node/TurnLeft_LOC_IAction.h>
#include <BT_ROS_Node/ReturnManeuverAction.h>
#include <BT_ROS_Node/TurnRight_OvertakingAction.h>
#include <BT_ROS_Node/TurnRight_ConvergingAction.h>
#include <BT_ROS_Node/TurnRight_Heads_onAction.h>
#include <BT_ROS_Node/trajectorygen1Action.h>
#include <BT_ROS_Node/trajectorygen2Action.h>
#include <BT_ROS_Node/trajectorygen3Action.h>
#include <std_srvs/Trigger.h>



static int smincondition = 0;
static int TurnTime_calculated = 0;
static int nextwaypointidentified = 0;
static int nextwaypointidentified1 = 0;
static int nextwaypointidentified2 = 0;
static int LOC_ICollisionfreepath = 0;
static int Heads_onCollisionfreepath = 0;
static int OvertakingCollisionfreepath = 0;
static int ConvergingCollisionfreepath = 0;
static int conflictfreepath1 = 0;
static int conflictfreepath2 = 0;
static int conflictfreepath3 = 0;
static int rank0 = 1;
static int rank1 = 1;

   
namespace DummyNodes_ros
{

typedef actionlib::SimpleActionClient<BT_ROS_Node::findreturnwaypointAction> findreturnwaypointActionclient;
typedef actionlib::SimpleActionClient<BT_ROS_Node::findnextwaypointAction> findnextwaypointActionclient;
typedef actionlib::SimpleActionClient<BT_ROS_Node::findnextwaypoint2Action> findnextwaypoint2Actionclient;
typedef actionlib::SimpleActionClient<BT_ROS_Node::findnextwaypoint3Action> findnextwaypoint3Actionclient;
typedef actionlib::SimpleActionClient<BT_ROS_Node::TurnRight_LOC_IAction> TurnRight_LOC_IActionclient;
typedef actionlib::SimpleActionClient<BT_ROS_Node::ReturnManeuverAction> ReturnManeuverActionclient;
typedef actionlib::SimpleActionClient<BT_ROS_Node::TurnLeft_LOC_IAction> TurnLeft_LOC_IActionclient;
typedef actionlib::SimpleActionClient<BT_ROS_Node::TurnRight_OvertakingAction> TurnRight_OvertakingActionclient;
typedef actionlib::SimpleActionClient<BT_ROS_Node::TurnRight_ConvergingAction> TurnRight_ConvergingActionclient;
typedef actionlib::SimpleActionClient<BT_ROS_Node::TurnRight_Heads_onAction> TurnRight_Heads_onActionclient;
typedef actionlib::SimpleActionClient<BT_ROS_Node::trajectorygen1Action> trajectorygen1Actionclient;
typedef actionlib::SimpleActionClient<BT_ROS_Node::trajectorygen2Action> trajectorygen2Actionclient;
typedef actionlib::SimpleActionClient<BT_ROS_Node::trajectorygen3Action> trajectorygen3Actionclient;


class findreturnwaypoint: public BT::AsyncActionNode
{

    protected:
    ros::NodeHandle nh_findreturnwaypoint;
    bool finished_before_timeout;
    int targets;

    findreturnwaypointActionclient ac;
    bool aborted;
    public:

    findreturnwaypoint(const std::string& name, const BT::NodeConfiguration& config):
        BT::AsyncActionNode(name, config),ac("findreturnwaypoint",true)
    {

    }

    BT::NodeStatus tick() override;

   
    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<int>("goalpostion")};

    }

    virtual void halt() override
    {
        aborted = true;
    }

};

class findnextwaypoint: public BT::AsyncActionNode
{

    protected:    
    ros::NodeHandle nh_findnextwaypoint;
    bool finished_before_timeout;
    int targets;

    findnextwaypointActionclient ac;
    bool aborted;
    public:

    findnextwaypoint(const std::string& name, const BT::NodeConfiguration& config):
        BT::AsyncActionNode(name, config),ac("findnextwaypoint",true)
    {

    }

    BT::NodeStatus tick() override;

   
    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<int>("goalpostion")};

    }

    virtual void halt() override
    {
        aborted = true;
    }

};
class findnextwaypoint2: public BT::AsyncActionNode
{

    protected:    
    ros::NodeHandle nh_findnextwaypoint2;
    bool finished_before_timeout;
    int targets;

    findnextwaypoint2Actionclient ac;
    bool aborted;
    public:

    findnextwaypoint2(const std::string& name, const BT::NodeConfiguration& config):
        BT::AsyncActionNode(name, config),ac("findnextwaypoint2",true)
    {

    }

    BT::NodeStatus tick() override;

   
    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<int>("goalpostion")};

    }

    virtual void halt() override
    {
        aborted = true;
    }

};

class findnextwaypoint3: public BT::AsyncActionNode
{

    protected:    
    ros::NodeHandle nh_findnextwaypoint3;
    bool finished_before_timeout;
    int targets;

    findnextwaypoint3Actionclient ac;
    bool aborted;
    public:

    findnextwaypoint3(const std::string& name, const BT::NodeConfiguration& config):
        BT::AsyncActionNode(name, config),ac("findnextwaypoint3",true)
    {

    }

    BT::NodeStatus tick() override;

   
    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<int>("goalpostion")};

    }

    virtual void halt() override
    {
        aborted = true;
    }

};

class TurnRight_LOC_I: public BT::AsyncActionNode
{

    protected:
    ros::NodeHandle nh_TurnRight_LOC_I;
    bool finished_before_timeout;
    int targets;

    TurnRight_LOC_IActionclient ac;
    bool aborted;
    public:

    TurnRight_LOC_I(const std::string& name, const BT::NodeConfiguration& config):
        BT::AsyncActionNode(name, config),ac("TurnRight_LOC_I",true)
    {

    }

    BT::NodeStatus tick() override;

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<int>("goalpostion")};

    }

    virtual void halt() override
    {
        aborted = true;
    }

};
class ReturnManeuver: public BT::AsyncActionNode
{

    protected:
    ros::NodeHandle nh_ReturnManeuver;
    bool finished_before_timeout;
    int targets;

    ReturnManeuverActionclient ac;
    bool aborted;
    public:

    ReturnManeuver(const std::string& name, const BT::NodeConfiguration& config):
        BT::AsyncActionNode(name, config),ac("ReturnManeuver",true)
    {

    }

    BT::NodeStatus tick() override;

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<int>("goalpostion")};

    }

    virtual void halt() override
    {
        aborted = true;
    }

};
class TurnLeft_LOC_I: public BT::AsyncActionNode
{

    protected:
    ros::NodeHandle nh_TurnLeft_LOC_I;
    bool finished_before_timeout;
    int targets;

    TurnLeft_LOC_IActionclient ac;
    bool aborted;
    public:

    TurnLeft_LOC_I(const std::string& name, const BT::NodeConfiguration& config):
        BT::AsyncActionNode(name, config),ac("TurnLeft_LOC_I",true)
    {

    }

    BT::NodeStatus tick() override;

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<int>("goalpostion")};

    }

    virtual void halt() override
    {
        aborted = true;
    }

};
class TurnRight_Overtaking: public BT::AsyncActionNode
{

    protected:
    ros::NodeHandle nh_TurnRight_Overtaking;
    bool finished_before_timeout;
    int targets;

    TurnRight_OvertakingActionclient ac;
    bool aborted;
    public:

    TurnRight_Overtaking(const std::string& name, const BT::NodeConfiguration& config):
        BT::AsyncActionNode(name, config),ac("TurnRight_Overtaking",true)
    {

    }

    BT::NodeStatus tick() override;

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<int>("goalpostion")};

    }

    virtual void halt() override
    {
        aborted = true;
    }

};


class TurnRight_Converging: public BT::AsyncActionNode
{

    protected:

    ros::NodeHandle nh_TurnRight_Converging;

   
    bool finished_before_timeout;
    int targets;

    TurnRight_ConvergingActionclient ac;
    bool aborted;
    public:

    TurnRight_Converging(const std::string& name, const BT::NodeConfiguration& config):
        BT::AsyncActionNode(name, config),ac("TurnRight_Converging",true)
    {

    }

    // You must override the virtual function tick()
    BT::NodeStatus tick() override;

   
    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<int>("goalpostion")};

    }

    virtual void halt() override
    {
        aborted = true;
    }

};


class TurnRight_Heads_on: public BT::AsyncActionNode
{

    protected:

    ros::NodeHandle nh_TurnRight_Heads_on;

   
    bool finished_before_timeout;
    int targets;

    TurnRight_Heads_onActionclient ac;
    bool aborted;
    public:

    TurnRight_Heads_on(const std::string& name, const BT::NodeConfiguration& config):
        BT::AsyncActionNode(name, config),ac("TurnRight_Heads_on",true)
    {

    }

    // You must override the virtual function tick()
    BT::NodeStatus tick() override;

   
    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<int>("goalpostion")};

    }

    virtual void halt() override
    {
        aborted = true;
    }

};
class trajectorygen1: public BT::AsyncActionNode
{

    protected:
    ros::NodeHandle nh_trajectorygen1;
   
    bool finished_before_timeout;
    int targets;

    trajectorygen1Actionclient ac;
    bool aborted;
    public:

    trajectorygen1(const std::string& name, const BT::NodeConfiguration& config):
        BT::AsyncActionNode(name, config),ac("trajectorygen1",true)
    {

    }

    BT::NodeStatus tick() override;

   
    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<int>("goalpostion")};

    }

    virtual void halt() override
    {
        aborted = true;
    }

};

class trajectorygen2: public BT::AsyncActionNode
{

    protected:
    ros::NodeHandle nh_trajectorygen2;
   
    bool finished_before_timeout;
    int targets;

    trajectorygen2Actionclient ac;
    bool aborted;
    public:

    trajectorygen2(const std::string& name, const BT::NodeConfiguration& config):
        BT::AsyncActionNode(name, config),ac("trajectorygen2",true)
    {

    }

    // You must override the virtual function tick()
    BT::NodeStatus tick() override;

   
    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<int>("goalpostion")};

    }

    virtual void halt() override
    {
        aborted = true;
    }

};
class trajectorygen3: public BT::AsyncActionNode
{

    protected:
    ros::NodeHandle nh_trajectorygen3;
   
    bool finished_before_timeout;
    int targets;

    trajectorygen3Actionclient ac;
    bool aborted;
    public:

    trajectorygen3(const std::string& name, const BT::NodeConfiguration& config):
        BT::AsyncActionNode(name, config),ac("trajectorygen3",true)
    {

    }

    // You must override the virtual function tick()
    BT::NodeStatus tick() override;

   
    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<int>("goalpostion")};

    }

    virtual void halt() override
    {
        aborted = true;
    }

};

BT::NodeStatus CheckBattery();

class GripperInterface
{
  public:
    GripperInterface() : _opened(true)
    {
    }

    BT::NodeStatus open();

    BT::NodeStatus close();

  private:
    bool _opened;
};

//--------------------------------------

// Example of custom SyncActionNode (synchronous action)
// without ports.
class ApproachObject : public BT::SyncActionNode
{
  public:
    ApproachObject(const std::string& name) :
        BT::SyncActionNode(name, {})
    {
    }

    // You must override the virtual function tick()
    BT::NodeStatus tick() override;
};



class AnnounceTask : public BT::SyncActionNode
{
  public:
    AnnounceTask(const std::string& name) :
        BT::SyncActionNode(name, {})
    {
    }

    // You must override the virtual function tick()
    BT::NodeStatus tick() override;
};

class ReciveSubmission : public BT::SyncActionNode
{
  public:
    ReciveSubmission(const std::string& name) :
        BT::SyncActionNode(name, {})
    {
    }

    // You must override the virtual function tick()
    BT::NodeStatus tick() override;
};

class Selection : public BT::SyncActionNode
{
  public:
    Selection(const std::string& name) :
        BT::SyncActionNode(name, {})
    {
    }

    // You must override the virtual function tick()
    BT::NodeStatus tick() override;
};


class Contract_MC : public BT::SyncActionNode
{
  public:
    Contract_MC(const std::string& name) :
        BT::SyncActionNode(name, {})
    {
    }

    // You must override the virtual function tick()
    BT::NodeStatus tick() override;
};


class Listen : public BT::SyncActionNode
{
  public:
    Listen(const std::string& name) :
        BT::SyncActionNode(name, {})
    {
    }

    // You must override the virtual function tick()
    BT::NodeStatus tick() override;
};

class CalculateTaskCost : public BT::SyncActionNode
{
  public:
    CalculateTaskCost(const std::string& name) :
        BT::SyncActionNode(name, {})
    {
    }

    // You must override the virtual function tick()
    BT::NodeStatus tick() override;
};

class CalculateActionCost : public BT::SyncActionNode
{
  public:
    CalculateActionCost(const std::string& name) :
        BT::SyncActionNode(name, {})
    {
    }

    // You must override the virtual function tick()
    BT::NodeStatus tick() override;
};

class Submit : public BT::SyncActionNode
{

  protected:
    ros::NodeHandle nh_submit;
    ros::Publisher submit_pub = nh_submit.advertise<std_msgs::Int32>("submit", 1);
    std_msgs::Int32 msg;
  public:
    Submit(const std::string& name) :
        BT::SyncActionNode(name, {})
    {
       msg.data = 15;
    submit_pub.publish(msg);
    }

    // You must override the virtual function tick()
    BT::NodeStatus tick() override;
};

class SetTaskIndicator : public BT::SyncActionNode
{
  public:
    SetTaskIndicator(const std::string& name) :
        BT::SyncActionNode(name, {})
    {
    }

    // You must override the virtual function tick()
    BT::NodeStatus tick() override;
};

class SetActionIndicator : public BT::SyncActionNode
{
  public:
    SetActionIndicator(const std::string& name) :
        BT::SyncActionNode(name, {})
    {
    }

    // You must override the virtual function tick()
    BT::NodeStatus tick() override;
};


class AddBT : public BT::SyncActionNode
{
  public:
    AddBT(const std::string& name) :
        BT::SyncActionNode(name, {})
    {
    }

    // You must override the virtual function tick()
    BT::NodeStatus tick() override;
};



BT::NodeStatus Returnwpt_identified();
BT::NodeStatus nextwpt_idnfd1();
BT::NodeStatus nextwpt_idnfd2();
BT::NodeStatus nextwpt_idnfd3();
BT::NodeStatus Heads_onCollisionfree();
BT::NodeStatus OvertakingCollisionfree();
BT::NodeStatus ConvergingCollisionfree();
BT::NodeStatus rank_0();
BT::NodeStatus rank_1();
BT::NodeStatus LOC_ICollisionfree();
BT::NodeStatus ManeuverSelected();
BT::NodeStatus ManeuverSelected1();
BT::NodeStatus ManeuverSelected2();
BT::NodeStatus minSep();




class SaySomething : public BT::SyncActionNode
{
  public:
    SaySomething(const std::string& name, const BT::NodeConfiguration& config)
      : BT::SyncActionNode(name, config)
    {
    }

    // You must override the virtual function tick()
    BT::NodeStatus tick() override;

    // It is mandatory to define this static method.
    static BT::PortsList providedPorts()
    {
        return{ BT::InputPort<std::string>("message") };
    }
};



BT::NodeStatus SaySomethingSimple(BT::TreeNode& self);


inline void RegisterNodes(BT::BehaviorTreeFactory& factory)
{
    static GripperInterface grip_singleton;

    factory.registerSimpleCondition("CheckBattery", std::bind(CheckBattery));
    factory.registerSimpleAction("OpenGripper", std::bind(&GripperInterface::open, &grip_singleton));
    factory.registerSimpleAction("CloseGripper", std::bind(&GripperInterface::close, &grip_singleton));
    factory.registerNodeType<ApproachObject>("ApproachObject");
    factory.registerNodeType<Contract_MC>("Contract_MC");
    factory.registerNodeType<Selection>("Selection");
    factory.registerNodeType<ReciveSubmission>("ReciveSubmission");
    factory.registerNodeType<AnnounceTask>("AnnounceTask");
    factory.registerNodeType<Submit>("Submit");
    factory.registerNodeType<CalculateTaskCost>("CalculateTaskCost");
    factory.registerNodeType<CalculateActionCost>("CalculateActionCost");
    factory.registerNodeType<Listen>("Listen");
    factory.registerNodeType<AddBT>("AddBT");
    factory.registerNodeType<SetTaskIndicator>("SetTaskIndicator");
    factory.registerNodeType<SetActionIndicator>("SetActionIndicator");
    factory.registerNodeType<findreturnwaypoint>("findreturnwaypoint");
    factory.registerNodeType<findnextwaypoint>("findnextwaypoint");
    factory.registerNodeType<findnextwaypoint2>("findnextwaypoint2");
    factory.registerNodeType<findnextwaypoint3>("findnextwaypoint3");
    factory.registerNodeType<TurnRight_Overtaking>("TurnRight_Overtaking");
    factory.registerNodeType<TurnRight_LOC_I>("TurnRight_LOC_I");
    factory.registerNodeType<TurnLeft_LOC_I>("TurnLeft_LOC_I");
    factory.registerNodeType<ReturnManeuver>("ReturnManeuver");
    factory.registerNodeType<TurnRight_Converging>("TurnRight_Converging");
    factory.registerNodeType<TurnRight_Heads_on>("TurnRight_Heads_on");
    factory.registerNodeType<trajectorygen1>("trajectorygen1");
    factory.registerNodeType<trajectorygen2>("trajectorygen2");
    factory.registerNodeType<trajectorygen3>("trajectorygen3");
    factory.registerNodeType<SaySomething>("SaySomething");

  

    factory.registerSimpleCondition("Returnwpt_identified", std::bind(Returnwpt_identified));
    factory.registerSimpleCondition("nextwpt_idnfd1", std::bind(nextwpt_idnfd1));
    factory.registerSimpleCondition("nextwpt_idnfd2", std::bind(nextwpt_idnfd2));
    factory.registerSimpleCondition("nextwpt_idnfd3", std::bind(nextwpt_idnfd3));
    factory.registerSimpleCondition("LOC_ICollisionfree", std::bind(LOC_ICollisionfree));
    factory.registerSimpleCondition("rank_0", std::bind(rank_0));
    factory.registerSimpleCondition("rank_1", std::bind(rank_1));
    factory.registerSimpleCondition("Heads_onCollisionfree", std::bind(Heads_onCollisionfree));
    factory.registerSimpleCondition("OvertakingCollisionfree", std::bind(OvertakingCollisionfree));
    factory.registerSimpleCondition("ConvergingCollisionfree", std::bind(ConvergingCollisionfree));
    factory.registerSimpleCondition("ManeuverSelected1", std::bind(ManeuverSelected1));
    factory.registerSimpleCondition("ManeuverSelected", std::bind(ManeuverSelected));
    factory.registerSimpleCondition("ManeuverSelected2", std::bind(ManeuverSelected2));
    factory.registerSimpleCondition("minSep", std::bind(minSep));
   
}

} // end namespace

#endif   // SIMPLE_BT_NODES_H
