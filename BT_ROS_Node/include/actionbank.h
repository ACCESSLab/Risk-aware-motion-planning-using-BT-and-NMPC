#include<iostream>
#include<string>
#include<queue>
#include<stack>
#include "behaviortree_cpp_v3/bt_factory.h"
#include "dummy_nodes_ros.h"
#include "tinyxml.h"
using namespace BT;


#define MAX_ACTION 20
#define MAX_DEPTH 20
enum actions
{
  findreturnwaypoint_a=0,findnextwaypoint_a=5, findnextwaypoint2_a=10, findnextwaypoint3_a=15 ,TurnRight_LOC_I_a=20,TurnLeft_LOC_I_a=25,TurnRight_Overtaking_a=30, TurnRight_Converging_a=35,TurnRight_Heads_on_a=40, ReturnManeuver_a=45,  trajectorygen1_a=50, trajectorygen2_a=55,trajectorygen3_a=60
};
enum condtions 
{
Returnwpt_identified_c=0,nextwpt_idnfd1_c=1, nextwpt_idnfd2_c=2,nextwpt_idnfd3_c=3,LOC_ICollisionfree_c=4,OvertakingCollisionfree_c=5, ConvergingCollisionfree_c=6,Heads_onCollisionfree_c=7, ManeuverSelected_c=8,ManeuverSelected1_c=9,ManeuverSelected2_c=10, rank_0_c=11, rank_1_c=12, minSep_c=13, noprecondtion_c=14
};

struct actionnode
{
    std::string name;
    int nodeID;
    int numPrec;
    actions action;
    condtions effect;
    condtions precond[15]={noprecondtion_c,noprecondtion_c,noprecondtion_c,noprecondtion_c,noprecondtion_c,noprecondtion_c,noprecondtion_c,noprecondtion_c};
    float cost;
    int dur;
};

float calculatemovetocost();
float calculatesearchcost();

struct actionnode actionbank[MAX_ACTION];

void creatactionbank();
int findaction(condtions precond);
std::string enum_string(condtions precond);
float estimatecost(condtions cause_f);
void updateActionPrecondition(int actionIndex, int precondIndex, condtions newPrecondition);
condtions intToenum(int num);
void expandBT(condtions cause, std::queue<condtions>& listOfPrecondtions);
void addSubBT(condtions cause,TiXmlElement* root,TiXmlElement* Sequence,std::queue<condtions>& listOfPrecondtions);
void expandSubBT(condtions cause,TiXmlElement* root);

int agentAvalablity(int dur,int prev);
void updatetimeline();;

int agentactioncapablity[5][5] ={{1,1,1,1,1},{1,1,1,1,1},{1,1,1,1,1},{1,1,1,1,1},{1,1,1,1,1}};

condtions intToenum(int num)
{
  switch(num)
    {
        case 0:
            return Returnwpt_identified_c;
        case 1:
            return nextwpt_idnfd1_c;
        case 2:
            return nextwpt_idnfd2_c;
        case 3:
             return nextwpt_idnfd3_c;
        case 4:
            return LOC_ICollisionfree_c;
        case 5:
            return OvertakingCollisionfree_c;
        case 6:
             return ConvergingCollisionfree_c;
        case 7:
             return Heads_onCollisionfree_c;
        case 8:
            return  ManeuverSelected_c;
        case 9:
            return  ManeuverSelected1_c;
        case 10:
            return  ManeuverSelected2_c;
        case 11:
            return  rank_0_c;
        case 12:
            return  rank_1_c;
        case 13:
            return  minSep_c;
        default:
            return noprecondtion_c;
    }
}

void creatactionbank()
{
    actionbank[0].name="findnextwaypoint2";
    actionbank[0].nodeID = 1;
    actionbank[0].action = findnextwaypoint2_a;
    actionbank[0].effect = nextwpt_idnfd2_c;
    actionbank[0].numPrec =0 ;
    actionbank[0].cost = 1;
    actionbank[0].dur = 3;
    
    actionbank[1].name="findreturnwaypoint";
    actionbank[1].nodeID = 2;
    actionbank[1].action = findreturnwaypoint_a;
    actionbank[1].effect = Returnwpt_identified_c;
    actionbank[1].numPrec =0 ;
    actionbank[1].cost = 5;
    actionbank[1].dur = 1;
    
    actionbank[2].name="findnextwaypoint";
    actionbank[2].nodeID = 3;
    actionbank[2].action = findnextwaypoint_a;
    actionbank[2].effect= nextwpt_idnfd1_c;
    actionbank[2].cost = 3;
    actionbank[2].dur = 2;
    
    actionbank[11].name="ReturnManeuver";
    actionbank[11].nodeID = 4;
    actionbank[11].action = ReturnManeuver_a;
    actionbank[11].numPrec =1;
    actionbank[11].precond[0]=LOC_ICollisionfree_c;
    actionbank[11].effect =ManeuverSelected2_c;
    actionbank[11].cost = 2;
    actionbank[11].dur = 2;
    
    actionbank[12].name="TurnLeft_LOC_I";
    actionbank[12].nodeID = 5;
    actionbank[12].action = TurnLeft_LOC_I_a;
    actionbank[12].numPrec =1;
    actionbank[12].precond[0]=rank_1_c;
    actionbank[12].effect =LOC_ICollisionfree_c;
    actionbank[12].cost = 2;
    actionbank[12].dur = 2;
    
    actionbank[10].name="TurnRight_Overtaking";
    actionbank[10].nodeID = 6;
    actionbank[10].action = TurnRight_Overtaking_a;
    actionbank[10].numPrec =0;
    actionbank[10].effect =OvertakingCollisionfree_c;
    actionbank[10].cost = 2;
    actionbank[10].dur = 2;
    
    actionbank[3].name="TurnRight_LOC_I";
    actionbank[3].nodeID = 7;
    actionbank[3].action = TurnRight_LOC_I_a;
    actionbank[3].numPrec =0;
    //actionbank[3].precond[0]=rank_0_c;
    actionbank[3].effect =rank_0_c;
    actionbank[3].cost = 2;
    actionbank[3].dur = 2;
    
    actionbank[4].name="trajectorygen2";
    actionbank[4].nodeID = 5;
    actionbank[4].action = trajectorygen2_a;
    actionbank[4].numPrec =3;
    actionbank[4].precond[2]=Returnwpt_identified_c;
    actionbank[4].precond[1]=nextwpt_idnfd1_c;
    actionbank[4].precond[0]=noprecondtion_c;
    actionbank[4].effect =ManeuverSelected_c;
    actionbank[4].cost = 1;
    actionbank[4].dur = 1; 
   
    actionbank[5].name="TurnRight_Converging";
    actionbank[5].nodeID = 6;
    actionbank[5].action = TurnRight_Converging_a;
    actionbank[5].numPrec =0;
    actionbank[5].effect =ConvergingCollisionfree_c;
    actionbank[5].cost = 1;
    actionbank[5].dur = 3;

    actionbank[6].name="trajectorygen1";
    actionbank[6].nodeID = 7;
    actionbank[6].action = trajectorygen1_a;
    actionbank[6].numPrec =3;
    actionbank[6].precond[2]=Returnwpt_identified_c;
    actionbank[6].precond[1]=nextwpt_idnfd1_c;
    actionbank[6].precond[0]=LOC_ICollisionfree_c;
    //actionbank[6].precond[4]=
    actionbank[6].effect =minSep_c;
    actionbank[6].cost = 1;
    actionbank[6].dur = 3;
    
    actionbank[7].name="trajectorygen3";
    actionbank[7].nodeID = 8;
    actionbank[7].action = trajectorygen3_a;
    actionbank[7].numPrec =3 ;
    actionbank[7].precond[2]=Returnwpt_identified_c;
    actionbank[7].precond[1]=nextwpt_idnfd3_c;
    actionbank[7].precond[0]=Heads_onCollisionfree_c;
    actionbank[7].effect = ManeuverSelected1_c;
    actionbank[7].cost = 1;
    actionbank[7].dur = 3;
    
    actionbank[8].name="findnextwaypoint3";
    actionbank[8].nodeID = 9;
    actionbank[8].action = findnextwaypoint3_a;
    actionbank[8].effect = nextwpt_idnfd3_c;
    actionbank[8].numPrec =0 ;
    actionbank[8].cost = 1;
    actionbank[8].dur = 3;
    
    actionbank[9].name="TurnRight_Heads_on";
    actionbank[9].nodeID = 10;
    actionbank[9].action = TurnRight_Heads_on_a;
    actionbank[9].numPrec =0;
    actionbank[9].effect =Heads_onCollisionfree_c;
    actionbank[9].cost = 2;
    actionbank[9].dur = 2;
}

int findaction(condtions precond)
{
    int index = -1;
    for(int i=0;i<MAX_ACTION;i++)
    {
      if(precond == actionbank[i].effect)  
       {index = i;
       break;}
       
    }
    
    return index;
}

void updateActionPrecondition(int actionIndex, int precondIndex, condtions newPrecondition)
{
    if (actionIndex >= 0 && actionIndex < MAX_ACTION && precondIndex >= 0 && precondIndex < 10)
    {
        actionbank[actionIndex].precond[precondIndex] = newPrecondition;
    }
    else
    {
        std::cerr << "Error: Invalid actionIndex or precondIndex" << std::endl;
    }
}
std::string enum_string(condtions precond)
{
    switch(precond)
    {
        case Returnwpt_identified_c:
            return "Returnwpt_identified";
        case nextwpt_idnfd1_c:
            return "nextwpt_idnfd1";
        case nextwpt_idnfd2_c:
            return "nextwpt_idnfd2";
        case nextwpt_idnfd3_c:
            return "nextwpt_idnfd3";
        case LOC_ICollisionfree_c:
            return "LOC_ICollisionfree";
        case rank_0_c:
            return "rank_0";
        case rank_1_c:
            return "rank_1";
        case Heads_onCollisionfree_c:
            return "Heads_onCollisionfree";
        case OvertakingCollisionfree_c:
            return "OvertakingCollisionfree";
        case ConvergingCollisionfree_c:
            return "ConvergingCollisionfree";
        case ManeuverSelected_c:
             return "ManeuverSelected";
        case  ManeuverSelected1_c:
            return "ManeuverSelected1";
        case  ManeuverSelected2_c:
            return "ManeuverSelected2";
        case  minSep_c:
            return "minSep";
        default:
            return "noprecondtion";
    }
    
}


