#include <ros/ros.h>
#include <iostream>
#include <mutex>
#include <future>
#include <queue>
#include <string>

#include <std_msgs/Int32.h>
#include "BT_ROS_Node/bid.h"
#include "BT_ROS_Node/contract.h"
#include "actionbank.h"
#include "dummy_nodes_ros.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#ifdef ZMQ_FOUND
#include "behaviortree_cpp_v3/loggers/bt_zmq_publisher.h"
#endif

using namespace BT;
using namespace DummyNodes_ros;

const std::string BT_FOLDER = "/catkin_ws/src/BehaviorTreeCPP/examples/";

// Task state (assuming there are only five tasks)
int taskassigned[5]  = {0, 0, 0, 0, 0};
int btsynthesized[5] = {0, 0, 0, 0, 0};
int conflict_type;   // 0 = overtaking, 1 = converging, 2 = head-on

ros::Publisher agentTaskBidPub;

// ---------------- ROS callback ----------------

void mcContractCallback(const BT_ROS_Node::contract::ConstPtr& msg)
{
    if (msg->winner == 2 || msg->winner == 3)
    {
        conflict_type = msg->level;
        std::cout << "...UAV 2 is the winner..." << std::endl;
        taskassigned[msg->taskID] = 1;
    }
}

// ---------------- BT synthesis ----------------

void expandSubBT(condtions cause, TiXmlElement* root)
{
    int index = findaction(cause);

    TiXmlElement* behaviorTree = new TiXmlElement("BehaviorTree");
    behaviorTree->SetAttribute("ID", enum_string(cause) + "sub");
    root->LinkEndChild(behaviorTree);

    TiXmlElement* fallback = new TiXmlElement("Fallback ");
    behaviorTree->LinkEndChild(fallback);
    fallback->LinkEndChild(new TiXmlElement("Condition ID=\"" + enum_string(cause) + "\""));

    TiXmlElement* sequence = new TiXmlElement("Sequence ");
    fallback->LinkEndChild(sequence);

    for (int i = 0; i < actionbank[index].numPrec; i++)
    {
        condtions precond = actionbank[index].precond[i];
        sequence->LinkEndChild(new TiXmlElement("Condition ID=\"" + enum_string(precond) + "\""));
        std::cout << enum_string(precond) << std::endl;
    }

    // Action goes at the end
    sequence->LinkEndChild(new TiXmlElement("Action ID=\"" + actionbank[index].name + "\" goalpostion=\"10\" "));
    std::cout << actionbank[index].name << std::endl;
}

void addSubBT(condtions cause, TiXmlElement* root, TiXmlElement* sequence,
              std::queue<condtions>& listOfPrecondtions)
{
    int index = findaction(cause);

    // Set the collision-free precondition of action 4 based on the conflict type
    switch (conflict_type)
    {
        case 0: updateActionPrecondition(4, 0, OvertakingCollisionfree_c); break;
        case 1: updateActionPrecondition(4, 0, ConvergingCollisionfree_c); break;
        case 2: updateActionPrecondition(4, 0, Heads_onCollisionfree_c);   break;
    }

    for (int i = 0; i < actionbank[index].numPrec; i++)
    {
        condtions precond = actionbank[index].precond[i];
        sequence->LinkEndChild(new TiXmlElement("SubTree ID=\"" + enum_string(precond) + "sub\""));
        std::cout << enum_string(precond) << std::endl;
        expandSubBT(precond, root);
        listOfPrecondtions.push(precond);
    }

    // Action goes at the end
    sequence->LinkEndChild(new TiXmlElement("Action ID=\"" + actionbank[index].name + "\" goalpostion=\"10\" "));
    std::cout << actionbank[index].name << std::endl;
}

void expandBT(condtions cause, std::queue<condtions>& listOfPrecondtions, const std::string& filename)
{
    TiXmlDocument doc;
    doc.LinkEndChild(new TiXmlDeclaration("1.0", "", ""));

    TiXmlElement* root = new TiXmlElement("root");
    root->SetAttribute("main_tree_to_execute", "MainTree");
    doc.LinkEndChild(root);

    TiXmlElement* behaviorTree = new TiXmlElement("BehaviorTree");
    behaviorTree->SetAttribute("ID", "MainTree");
    root->LinkEndChild(behaviorTree);

    TiXmlElement* fallback = new TiXmlElement("Fallback ");
    behaviorTree->LinkEndChild(fallback);
    fallback->LinkEndChild(new TiXmlElement("Condition ID=\"" + enum_string(cause) + "\""));

    TiXmlElement* sequence = new TiXmlElement("Sequence ");
    fallback->LinkEndChild(sequence);

    addSubBT(cause, root, sequence, listOfPrecondtions);
    doc.SaveFile(BT_FOLDER + filename);
}

// ---------------- Node registration ----------------

void RegisterActions(BehaviorTreeFactory* factory)
{
    factory->registerNodeType<SaySomething>("SaySomething");
    factory->registerNodeType<findreturnwaypoint>("findreturnwaypoint");
    factory->registerNodeType<findnextwaypoint>("findnextwaypoint");
    factory->registerNodeType<findnextwaypoint2>("findnextwaypoint2");
    factory->registerNodeType<findnextwaypoint3>("findnextwaypoint3");
    factory->registerNodeType<TurnRight_LOC_I>("TurnRight_LOC_I");
    factory->registerNodeType<TurnLeft_LOC_I>("TurnLeft_LOC_I");
    factory->registerNodeType<ReturnManeuver>("ReturnManeuver");
    factory->registerNodeType<TurnRight_Overtaking>("TurnRight_Overtaking");
    factory->registerNodeType<TurnRight_Converging>("TurnRight_Converging");
    factory->registerNodeType<TurnRight_Heads_on>("TurnRight_Heads_on");
    factory->registerNodeType<trajectorygen1>("trajectorygen1");
    factory->registerNodeType<trajectorygen2>("trajectorygen2");
    factory->registerNodeType<trajectorygen3>("trajectorygen3");

    factory->registerSimpleCondition("Returnwpt_identified",    std::bind(Returnwpt_identified));
    factory->registerSimpleCondition("nextwpt_idnfd1",          std::bind(nextwpt_idnfd1));
    factory->registerSimpleCondition("nextwpt_idnfd2",          std::bind(nextwpt_idnfd2));
    factory->registerSimpleCondition("nextwpt_idnfd3",          std::bind(nextwpt_idnfd3));
    factory->registerSimpleCondition("Heads_onCollisionfree",   std::bind(Heads_onCollisionfree));
    factory->registerSimpleCondition("LOC_ICollisionfree",      std::bind(LOC_ICollisionfree));
    factory->registerSimpleCondition("rank_0",                  std::bind(rank_0));
    factory->registerSimpleCondition("rank_1",                  std::bind(rank_1));
    factory->registerSimpleCondition("OvertakingCollisionfree", std::bind(OvertakingCollisionfree));
    factory->registerSimpleCondition("ConvergingCollisionfree", std::bind(ConvergingCollisionfree));
    factory->registerSimpleCondition("ManeuverSelected",        std::bind(ManeuverSelected));
    factory->registerSimpleCondition("ManeuverSelected1",       std::bind(ManeuverSelected1));
    factory->registerSimpleCondition("minSep",                  std::bind(minSep));
}

// ---------------- Main ----------------

int main(int argc, char** argv)
{
    ros::init(argc, argv, "agent2");
    ros::NodeHandle agent2;

    ros::Subscriber agentcontract = agent2.subscribe("sep1TaskContract1", 1, mcContractCallback);
    agentTaskBidPub = agent2.advertise<BT_ROS_Node::bid>("sep1TaskBid", 1);

    // Signal level 2 activation
    ros::Publisher startPub = agent2.advertise<std_msgs::Int32>("activateLevel2", 0);
    std_msgs::Int32 start;
    start.data = 1;
    startPub.publish(start);

    BehaviorTreeFactory factory;
    RegisterActions(&factory);

    Tree tree1;
    Tree tree2 = factory.createTreeFromFile(BT_FOLDER + "separation3.xml");
    PublisherZMQ publisher_zmq(tree2, 20, 1550, 1555);  // Groot monitoring

    creatactionbank();
    std::cout << "...UAV 3 Started..." << std::endl;

    std::queue<condtions> listOfPrecondtions;
    NodeStatus status1 = NodeStatus::RUNNING;
    NodeStatus status2 = NodeStatus::RUNNING;
    std::mutex mtx_taskassigned;
    std::mutex mtx_btsynthesized;

    // Task 0: minimum separation
    auto task1 = std::async(std::launch::async, [&]() {
        while (ros::ok() && status1 == NodeStatus::RUNNING)
        {
            mtx_taskassigned.lock();
            if (taskassigned[0] == 1)
            {
                mtx_btsynthesized.lock();
                if (btsynthesized[0] == 0)
                {
                    std::cout << "...UAV BT synthesized...\n" << std::endl;
                    expandBT(minSep_c, listOfPrecondtions, "separation2.xml");
                    tree1 = factory.createTreeFromFile(BT_FOLDER + "separation2.xml");
                    btsynthesized[0] = 1;
                }
                else
                {
                    status1 = tree1.tickRoot();
                }
                mtx_btsynthesized.unlock();
            }
            mtx_taskassigned.unlock();
            ros::spinOnce();
        }
    });

    // Task 1: maneuver selection
    auto task2 = std::async(std::launch::async, [&]() {
        while (ros::ok() && status2 == NodeStatus::RUNNING)
        {
            mtx_taskassigned.lock();
            if (taskassigned[1] == 1)
            {
                mtx_btsynthesized.lock();
                if (btsynthesized[1] == 0)
                {
                    expandBT(ManeuverSelected_c, listOfPrecondtions, "separation3.xml");
                    btsynthesized[1] = 1;
                }
                else
                {
                    status2 = tree2.tickRoot();
                }
                mtx_btsynthesized.unlock();
            }
            mtx_taskassigned.unlock();
            ros::spinOnce();
        }
    });

    task1.wait();
    task2.wait();
    return 0;
}