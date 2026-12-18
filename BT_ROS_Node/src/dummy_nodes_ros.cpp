#include "dummy_nodes_ros.h"

// This function must be implemented in the .cpp file to create
// a plugin that can be loaded at run-time
BT_REGISTER_NODES(factory)
{
    DummyNodes_ros::RegisterNodes(factory);
}

namespace DummyNodes_ros
{


BT::NodeStatus findreturnwaypoint::tick()
{
    ac.waitForServer(); //will wait for infinite time

    //ROS_INFO("Action findreturnwaypoint server started, sending goal.");
    int val;
    if(!getInput<int>("goalpostion",val))
    {
        throw BT::RuntimeError("missing required input goalpostion");
    }


    BT_ROS_Node::findreturnwaypointGoal goal;
    goal.detected = 1;
    ac.sendGoal(goal);
    ros::Time start_time = ros::Time::now();
     while(!aborted && !ac.waitForResult(ros::Duration(0.02)))
     {
       //pool until the action succeded
     }
    ros::Duration elapsed_time = ros::Time::now() - start_time;
    ROS_INFO("Action completed successfully. Elapsed time: %f seconds", elapsed_time.toSec());
    std::cout << " " << std::endl;    
    std::cout << "The return waypoint is calculated" << std::endl;
    std::cout << " " << std::endl;
    return BT::NodeStatus::SUCCESS;

}

BT::NodeStatus findnextwaypoint::tick()
{
    ac.waitForServer(); //will wait for infinite time

    int val;
    if(!getInput<int>("goalpostion",val))
    {
        throw BT::RuntimeError("missing required input goalpostion");
    }


    BT_ROS_Node::findnextwaypointGoal goal;
    goal.remainwypt = 1;
    ac.sendGoal(goal);
    ros::Time start_time = ros::Time::now();
     while(!aborted && !ac.waitForResult(ros::Duration(0.02)))
     {
       //pool until the action succeded
     }
    ros::Duration elapsed_time = ros::Time::now() - start_time;
    ROS_INFO("Action completed successfully. Elapsed time: %f seconds", elapsed_time.toSec());
    std::cout << " " << std::endl;    
    std::cout << "The next waypoint of UAV is found" << std::endl;
    std::cout << " " << std::endl;
    return BT::NodeStatus::SUCCESS;

}
BT::NodeStatus findnextwaypoint2::tick()
{
    ac.waitForServer(); //will wait for infinite time

    int val;
    if(!getInput<int>("goalpostion",val))
    {
        throw BT::RuntimeError("missing required input goalpostion");
    }


    BT_ROS_Node::findnextwaypoint2Goal goal;
    goal.remainwypt2 = 1;
    ac.sendGoal(goal);
    ros::Time start_time = ros::Time::now();
     while(!aborted && !ac.waitForResult(ros::Duration(0.02)))
     {
       //pool until the action succeded
     }
    ros::Duration elapsed_time = ros::Time::now() - start_time;
    ROS_INFO("Action completed successfully. Elapsed time: %f seconds", elapsed_time.toSec());
    std::cout << " " << std::endl;    
    std::cout << "The next waypoint of UAV is found for UAV 3" << std::endl;
    std::cout << " " << std::endl;
    return BT::NodeStatus::SUCCESS;

}
BT::NodeStatus findnextwaypoint3::tick()
{
    ac.waitForServer(); //will wait for infinite time

    int val;
    if(!getInput<int>("goalpostion",val))
    {
        throw BT::RuntimeError("missing required input goalpostion");
    }

    
    BT_ROS_Node::findnextwaypoint3Goal goal;
    goal.remainwypt3 = 1;
    ac.sendGoal(goal);
    ros::Time start_time = ros::Time::now();
     while(!aborted && !ac.waitForResult(ros::Duration(0.02)))
     {
       //pool until the action succeded
     }
    ros::Duration elapsed_time = ros::Time::now() - start_time;
    ROS_INFO("Action completed successfully. Elapsed time: %f seconds", elapsed_time.toSec());
    std::cout << " " << std::endl;    
    std::cout << "The next waypoint of UAV is found for UAV" << std::endl;
    std::cout << " " << std::endl;
    return BT::NodeStatus::SUCCESS;

}

BT::NodeStatus TurnRight_Overtaking::tick()
{
    ac.waitForServer(); //will wait for infinite time

    int val;
    if(!getInput<int>("goalpostion",val))
    {
        throw BT::RuntimeError("missing required input goalpostion");
    }


    BT_ROS_Node::TurnRight_OvertakingGoal goal;
    goal.theta = 1;
    ac.sendGoal(goal);
    ros::Time start_time = ros::Time::now();
     while(!aborted && !ac.waitForResult(ros::Duration(0.02)))
     {
       //pool until the action succeded
     }
    ros::Duration elapsed_time = ros::Time::now() - start_time;
    ROS_INFO("Action completed successfully. Elapsed time: %f seconds", elapsed_time.toSec());
    std::cout << " " << std::endl;    
    std::cout << "Heading angle of UAV1 is changed" << std::endl;
    std::cout << " " << std::endl;
    return BT::NodeStatus::SUCCESS;

}

BT::NodeStatus TurnRight_LOC_I::tick()
{
    ac.waitForServer(); //will wait for infinite time

    int val;
    if(!getInput<int>("goalpostion",val))
    {
        throw BT::RuntimeError("missing required input goalpostion");
    }


    BT_ROS_Node::TurnRight_LOC_IGoal goal;
    goal.loc = 1;
    ac.sendGoal(goal);
    ros::Time start_time = ros::Time::now();
     while(!aborted && !ac.waitForResult(ros::Duration(0.02)))
     {
       //pool until the action succeded
     }
    ros::Duration elapsed_time = ros::Time::now() - start_time;
    ROS_INFO("Action completed successfully. Elapsed time: %f seconds", elapsed_time.toSec());
    std::cout << " " << std::endl;    
    std::cout << "The right turn direction selected" << std::endl;
    std::cout << " " << std::endl;
    return BT::NodeStatus::SUCCESS;

}
BT::NodeStatus ReturnManeuver::tick()
{
    ac.waitForServer(); //will wait for infinite time

    int val;
    if(!getInput<int>("goalpostion",val))
    {
        throw BT::RuntimeError("missing required input goalpostion");
    }


    BT_ROS_Node::ReturnManeuverGoal goal;
    goal.selected = 1;
    ac.sendGoal(goal);
    ros::Time start_time = ros::Time::now();
     while(!aborted && !ac.waitForResult(ros::Duration(0.02)))
     {
       //pool until the action succeded
     }
    ros::Duration elapsed_time = ros::Time::now() - start_time;
    ROS_INFO("Action completed successfully. Elapsed time: %f seconds", elapsed_time.toSec());
    std::cout << " " << std::endl;    
    std::cout << "The maneuver is selected" << std::endl;
    std::cout << " " << std::endl;
    return BT::NodeStatus::SUCCESS;

}
BT::NodeStatus TurnLeft_LOC_I::tick()
{
    ac.waitForServer(); //will wait for infinite time

    int val;
    if(!getInput<int>("goalpostion",val))
    {
        throw BT::RuntimeError("missing required input goalpostion");
    }


    BT_ROS_Node::TurnLeft_LOC_IGoal goal;
    goal.loc1 = 1;
    ac.sendGoal(goal);
    ros::Time start_time = ros::Time::now();
     while(!aborted && !ac.waitForResult(ros::Duration(0.02)))
     {
       //pool until the action succeded
     }
    ros::Duration elapsed_time = ros::Time::now() - start_time;
    ROS_INFO("Action completed successfully. Elapsed time: %f seconds", elapsed_time.toSec());
    std::cout << " " << std::endl;    
    std::cout << "The left turn direction selected" << std::endl;
    std::cout << " " << std::endl;
    return BT::NodeStatus::SUCCESS;

}

BT::NodeStatus TurnRight_Converging::tick()
{
    ac.waitForServer(); //will wait for infinite time

    int val;
    if(!getInput<int>("goalpostion",val))
    {
        throw BT::RuntimeError("missing required input goalpostion");
    }


    BT_ROS_Node::TurnRight_ConvergingGoal goal;
    goal.beta = 1;
    ac.sendGoal(goal);
    ros::Time start_time = ros::Time::now();
     while(!aborted && !ac.waitForResult(ros::Duration(0.02)))
     {
       //pool until the action succeded
     }
    ros::Duration elapsed_time = ros::Time::now() - start_time;
    ROS_INFO("Action completed successfully. Elapsed time: %f seconds", elapsed_time.toSec());
    std::cout << " " << std::endl;    
    std::cout << "The right turn direction selected" << std::endl;
    std::cout << " " << std::endl;
    return BT::NodeStatus::SUCCESS;

}
BT::NodeStatus TurnRight_Heads_on::tick()
{
    ac.waitForServer(); //will wait for infinite time

    int val;
    if(!getInput<int>("goalpostion",val))
    {
        throw BT::RuntimeError("missing required input goalpostion");
    }


    BT_ROS_Node::TurnRight_Heads_onGoal goal;
    goal.alpha = 1;
    ac.sendGoal(goal);
    ros::Time start_time = ros::Time::now();
     while(!aborted && !ac.waitForResult(ros::Duration(0.02)))
     {
       //pool until the action succeded
     }
    ros::Duration elapsed_time = ros::Time::now() - start_time;
    ROS_INFO("Action completed successfully. Elapsed time: %f seconds", elapsed_time.toSec());
    std::cout << " " << std::endl;    
    std::cout << "The right turn direction selected" << std::endl;
    std::cout << " " << std::endl;
    return BT::NodeStatus::SUCCESS;

}


BT::NodeStatus trajectorygen1::tick()
{
    ac.waitForServer(); //will wait for infinite time
    int val;
    if(!getInput<int>("goalpostion",val))
    {
        throw BT::RuntimeError("missing required input goalpostion");
    }


    BT_ROS_Node::trajectorygen1Goal goal;
    goal.start1 = 1;
    ac.sendGoal(goal);
    ros::Time start_time = ros::Time::now();
     while(!aborted && !ac.waitForResult(ros::Duration(0.02)))
     {
       //pool until the action succeded
     }
    ros::Duration elapsed_time = ros::Time::now() - start_time;
    ROS_INFO("Action completed successfully. Elapsed time: %f seconds", elapsed_time.toSec());
    std::cout << " " << std::endl;    
    std::cout << "trajectory generatted from NMPC" << std::endl;
    std::cout << " " << std::endl;
    return BT::NodeStatus::SUCCESS;

}



BT::NodeStatus trajectorygen2::tick()
{
    ac.waitForServer(); //will wait for infinite time

    int val;
    if(!getInput<int>("goalpostion",val))
    {
        throw BT::RuntimeError("missing required input goalpostion");
    }


    BT_ROS_Node::trajectorygen2Goal goal;
    goal.start = 1;
    ac.sendGoal(goal);
    ros::Time start_time = ros::Time::now();
     while(!aborted && !ac.waitForResult(ros::Duration(0.02)))
     {
       //pool until the action succeded
     }
    ros::Duration elapsed_time = ros::Time::now() - start_time;
    ROS_INFO("Action completed successfully. Elapsed time: %f seconds", elapsed_time.toSec());
    std::cout << " " << std::endl;    
    std::cout << "trajectory generatted from NMPC" << std::endl;
    std::cout << " " << std::endl;
    return BT::NodeStatus::SUCCESS;

}
BT::NodeStatus trajectorygen3::tick()
{
    ac.waitForServer(); //will wait for infinite time

    int val;
    if(!getInput<int>("goalpostion",val))
    {
        throw BT::RuntimeError("missing required input goalpostion");
    }


    BT_ROS_Node::trajectorygen3Goal goal;
    goal.start3 = 1;
    ac.sendGoal(goal);
    ros::Time start_time = ros::Time::now();
     while(!aborted && !ac.waitForResult(ros::Duration(0.02)))
     {
       //pool until the action succeded
     }
    ros::Duration elapsed_time = ros::Time::now() - start_time;
    ROS_INFO("Action completed successfully. Elapsed time: %f seconds", elapsed_time.toSec());
    std::cout << " " << std::endl;    
    std::cout << "trajectory generatted from NMPC" << std::endl;
    std::cout << " " << std::endl;
    return BT::NodeStatus::SUCCESS;

}
BT::NodeStatus CheckBattery()
{
    std::cout << "[ Battery: OK ]" << std::endl;
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus GripperInterface::open()
{
    _opened = true;
    std::cout << "GripperInterface::open" << std::endl;
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus GripperInterface::close()
{
    std::cout << "GripperInterface::close" << std::endl;
    _opened = false;
    return BT::NodeStatus::SUCCESS;
}


BT::NodeStatus AnnounceTask::tick()
{
    std::cout << "AnnounceTask: " << this->name() << std::endl;
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus ReciveSubmission::tick()
{
    std::cout << "ReciveSubmission: " << this->name() << std::endl;
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus Selection::tick()
{
    std::cout << "Selection: " << this->name() << std::endl;
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus Contract_MC::tick()
{
    std::cout << "Selection: " << this->name() << std::endl;
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus Submit::tick()
{
    std::cout << "Submit: " << this->name() << std::endl;
    msg.data = 5;
    submit_pub.publish(msg);
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus CalculateTaskCost::tick()
{
    std::cout << "CalculateTaskCost: " << this->name() << std::endl;
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus CalculateActionCost::tick()
{
    std::cout << "CalculateActionCost: " << this->name() << std::endl;
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus Listen::tick()
{
    std::cout << "Listen: " << this->name() << std::endl;
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus AddBT::tick()
{
    std::cout << "AddBT: " << this->name() << std::endl;
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus SetActionIndicator::tick()
{
    std::cout << "SetActionIndicator: " << this->name() << std::endl;
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus SetTaskIndicator::tick()
{
    std::cout << "SetTaskIndicator: " << this->name() << std::endl;
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus Returnwpt_identified()
{
    if(TurnTime_calculated == 1)
    {
      std::cout << " " << std::endl;    
      std::cout << "[Return waypoint is found]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::SUCCESS;
    }
    else
    {
      std::cout << " " << std::endl;    
      std::cout << "[finding return waypoint]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::FAILURE;
    }
}

BT::NodeStatus nextwpt_idnfd1()
{
    if(nextwaypointidentified== 1)
    {
      std::cout << " " << std::endl;    
      std::cout << "[The start waypoint is adentified.]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::SUCCESS;
    }
    else
    {
      std::cout << " " << std::endl;    
      std::cout << "[Receiving the start waypoint]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::FAILURE;
    }
}

BT::NodeStatus nextwpt_idnfd2()
{
    if(nextwaypointidentified1== 1)
    {
      std::cout << " " << std::endl;    
      std::cout << "[The start waypoint is adentified for UAV 3.]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::SUCCESS;
    }
    else
    {
      std::cout << " " << std::endl;    
      std::cout << "[Receiving the start waypoint for UAV 3]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::FAILURE;
    }
}
BT::NodeStatus nextwpt_idnfd3()
{
    if(nextwaypointidentified2== 1)
    {
      std::cout << " " << std::endl;    
      std::cout << "[The start waypoint is adentified for UAV .]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::SUCCESS;
    }
    else
    {
      std::cout << " " << std::endl;    
      std::cout << "[Receiving the next waypoint for UAV ]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::FAILURE;
    }
}

BT::NodeStatus LOC_ICollisionfree()
{
    if(LOC_ICollisionfreepath== 1)
    {
      std::cout << " " << std::endl;    
      std::cout << "[The path has no conflict.]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::SUCCESS;
    }
    else
    {
      std::cout << " " << std::endl;    
      std::cout << "[The path has conflict ]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::FAILURE;
    }
}
BT::NodeStatus rank_0()
{
    if(rank0== 1)
    {
      std::cout << " " << std::endl;    
      std::cout << "[The path has no conflict.]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::SUCCESS;
    }
    else
    {
      std::cout << " " << std::endl;    
      std::cout << "[The path has conflict ]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::FAILURE;
    }
}
BT::NodeStatus rank_1()
{
    if(rank1== 1)
    {
      std::cout << " " << std::endl;    
      std::cout << "[The path has no conflict.]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::SUCCESS;
    }
    else
    {
      std::cout << " " << std::endl;    
      std::cout << "[The path has conflict ]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::FAILURE;
    }
}
BT::NodeStatus Heads_onCollisionfree()
{
    if(Heads_onCollisionfreepath== 1)
    {
      std::cout << " " << std::endl;    
      std::cout << "[The path has no conflict.]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::SUCCESS;
    }
    else
    {
      std::cout << " " << std::endl;    
      std::cout << "[The path has conflict ]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::FAILURE;
    }
}

BT::NodeStatus OvertakingCollisionfree()
{
    if(OvertakingCollisionfreepath== 1)
    {
      std::cout << " " << std::endl;    
      std::cout << "[The path has no conflict.]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::SUCCESS;
    }
    else
    {
      std::cout << " " << std::endl;    
      std::cout << "[The path has conflict ]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::FAILURE;
    }
}
BT::NodeStatus ConvergingCollisionfree()
{
    if(ConvergingCollisionfreepath== 1)
    {
      std::cout << " " << std::endl;    
      std::cout << "[The path has no conflict.]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::SUCCESS;
    }
    else
    {
      std::cout << " " << std::endl;    
      std::cout << "[The path has conflict]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::FAILURE;
    }
}
BT::NodeStatus ManeuverSelected()
{
    if(conflictfreepath2== 1)
    {
      std::cout << " " << std::endl;    
      std::cout << "[The path is conflict free.]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::SUCCESS;
    }
    else
    {
      std::cout << " " << std::endl;    
      std::cout << "[no conflict free path]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::FAILURE;
    }
}
BT::NodeStatus ManeuverSelected1()
{
    if(conflictfreepath3== 1)
    {
      std::cout << " " << std::endl;    
      std::cout << "[There is conflict free path.]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::SUCCESS;
    }
    else
    {
      std::cout << " " << std::endl;    
      std::cout << "[no conflict free path]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::FAILURE;
    }
}
BT::NodeStatus ManeuverSelected2()
{
    if(conflictfreepath1== 1)
    {
      std::cout << " " << std::endl;    
      std::cout << "[There is conflict free path.]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::SUCCESS;
    }
    else
    {
      std::cout << " " << std::endl;    
      std::cout << "[no conflict free path]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::FAILURE;
    }
}
BT::NodeStatus minSep()
{
    if(smincondition == 1)
    {
      std::cout << " " << std::endl;    
      std::cout << "[There is no separation loss.]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::SUCCESS;
    }
    else
    {
      std::cout << " " << std::endl;    
      std::cout << "[There is separation loss.]" << std::endl;
      std::cout << " " << std::endl;
      return BT::NodeStatus::FAILURE;
    }
}
BT::NodeStatus ApproachObject::tick()
{
    std::cout << "ApproachObject: " << this->name() << std::endl;
    return BT::NodeStatus::SUCCESS;
}


BT::NodeStatus SaySomething::tick()
{
    auto msg = getInput<std::string>("message");
    if (!msg)
    {
        throw BT::RuntimeError( "missing required input [message]: ", msg.error() );
    }

    std::cout << "Robot says: " << msg.value() << std::endl;
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus SaySomethingSimple(BT::TreeNode &self)
{
    auto msg = self.getInput<std::string>("message");
    if (!msg)
    {
        throw BT::RuntimeError( "missing required input [message]: ", msg.error() );
    }

    std::cout << "Robot says: " << msg.value() << std::endl;
    return BT::NodeStatus::SUCCESS;
}

}
