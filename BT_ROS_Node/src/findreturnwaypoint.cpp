#include <ros/ros.h>
#include <std_msgs/Int16.h>
#include <actionlib/server/simple_action_server.h>
#include <BT_ROS_Node/findreturnwaypointAction.h>
#include <BT_ROS_Node/trajectreturn.h>
#include <BT_ROS_Node/misc.h>
#include <cmath>
#include <iostream>
#include <string>

namespace
{
// Flight parameters
const double TAKE_OFF_TIME    = 149;   // s, climb to altitude at 20 m/s
const double COMPUTATION_TIME = 2;     // s
const double ALTITUDE         = 1220;  // m
const double CRUISE_SPEED     = 55;    // m/s

// Turn time for the return maneuver: sqrt(2 * Rs * tan(phi) / g)
const double RS          = 15000;                 // m
const double ROLL_ANGLE  = 30.0 * M_PI / 180.0;   // rad
const double G           = 9.81;                  // m/s^2
const double TURN_TIME   = std::sqrt((2 * RS * std::tan(ROLL_ANGLE)) / G);  // s

// WGS-84 ellipsoid
const double WGS84_A    = 6378137.0;        // semi-major axis, m
const double WGS84_B    = 6356752.314245;   // semi-minor axis, m
const double WGS84_E_SQ = 1 - std::pow(WGS84_B / WGS84_A, 2);  // eccentricity squared

double toRadians(double degrees) { return degrees * M_PI / 180.0; }

// GPS (lat, lon, alt) -> ECEF (Earth-Centered, Earth-Fixed)
void gpsToEcef(double latitude, double longitude, double altitude, double& x, double& y, double& z)
{
    double lat_rad = toRadians(latitude);
    double lon_rad = toRadians(longitude);
    double N = WGS84_A / std::sqrt(1 - WGS84_E_SQ * std::pow(std::sin(lat_rad), 2));
    x = (N + altitude) * std::cos(lat_rad) * std::cos(lon_rad);
    y = (N + altitude) * std::cos(lat_rad) * std::sin(lon_rad);
    z = (N * (1 - WGS84_E_SQ) + altitude) * std::sin(lat_rad);
}

// ECEF -> NED (North-East-Down) relative to the reference point (lat0, lon0, alt0)
void ecefToNed(double x, double y, double z, double lat0, double lon0, double alt0,
               double& north, double& east, double& down)
{
    double x0, y0, z0;
    gpsToEcef(lat0, lon0, alt0, x0, y0, z0);
    double dx = x - x0, dy = y - y0, dz = z - z0;

    double sin_lat0 = std::sin(toRadians(lat0)), cos_lat0 = std::cos(toRadians(lat0));
    double sin_lon0 = std::sin(toRadians(lon0)), cos_lon0 = std::cos(toRadians(lon0));

    north = -sin_lat0 * cos_lon0 * dx - sin_lat0 * sin_lon0 * dy + cos_lat0 * dz;
    east  = -sin_lon0 * dx + cos_lon0 * dy;
    down  = -cos_lat0 * cos_lon0 * dx - cos_lat0 * sin_lon0 * dy - sin_lat0 * dz;
    std::cout << "This is the output" << north << "north" << east << "east" << down << "down" << std::endl;
}
}  // namespace

class findreturnwaypointAction
{
public:
    explicit findreturnwaypointAction(const std::string& name)
        : as_(nh_, name, false), action_name_(name)
    {
        ROS_INFO("Return waypoint server started");

        as_.registerGoalCallback(boost::bind(&findreturnwaypointAction::goalCB, this));
        as_.registerPreemptCallback(boost::bind(&findreturnwaypointAction::preemptCB, this));

        // Conflict detection time from AgentFly
        conflictTimeSub_ = nh_.subscribe("conflictTime_notify", 1, &findreturnwaypointAction::conflictTimeCallback, this);

        // Latched publisher (the original passed `this` as the latch argument, which evaluates to true)
        returnTrajPub_ = nh_.advertise<BT_ROS_Node::trajectreturn>("return_traject", 10, true);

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
        feedback_.cpacur = msg.data;
        as_.publishFeedback(feedback_);

        if (feedback_.cpacur >= 150)
        {
            // UAV5 (UAV3 alternative: end 33.778946, -84.522994; reference 33.8760019, -84.3020306)
            planReturn(33.8760019, -84.3020306, 33.8825, -84.4358333, "Return waypoint is found for UAV5");
        }
        else if (feedback_.cpacur >= 100)
        {
            // UAV1
            planReturn(33.8096694, -84.39515, 33.778946, -84.522994, "Return waypoint is found");
        }

        std::cout << " The return waypoint is:" << lat_ << "," << lon_ << "," << alt_;
        std::cout << " The coordinates of the waypoint in NED frame is:" << north_ << "in the north direction"
                  << east_ << "in east direction" << down_ << "in the down direction" << std::endl;
    }

private:
    // Compute start and return waypoints, express the return point in NED relative
    // to the start point, publish it, and finish the action
    void planReturn(double lat_ref, double lon_ref, double latitude, double longitude, const char* log_msg)
    {
        calculateWaypoints(lat_ref, lon_ref, latitude, longitude);

        double x, y, z;
        gpsToEcef(lat_, lon_, alt_, x, y, z);
        ecefToNed(x, y, z, lat_start_, lon_start_, alt_start_, north_, east_, down_);

        BT_ROS_Node::trajectreturn traject;
        traject.pn = north_;
        traject.pe = east_;
        traject.z  = down_;
        returnTrajPub_.publish(traject);

        result_.cpadist = 1;
        ROS_INFO("%s", log_msg);
        ROS_INFO("%s: Succeeded", action_name_.c_str());
        as_.setSucceeded(result_);
    }

    // Start waypoint: first point reached after the detection time.
    // Return waypoint: first point reached after the detection time plus the turn time.
    void calculateWaypoints(double lat_ref, double lon_ref, double latitude, double longitude)
    {
        double distance = misc::countHorizontalDistanceTo(lon_ref, lat_ref, longitude, latitude, ALTITUDE);
        int n = static_cast<int>(std::floor(distance / 100));  // ~100 m interpolation steps

        double lat_step = (latitude - lat_ref) / n;
        double lon_step = (longitude - lon_ref) / n;
        double step_time_s = (distance / n) / CRUISE_SPEED;

        double start_time  = detection_time_ + (COMPUTATION_TIME - TAKE_OFF_TIME);
        double return_time = detection_time_ + (COMPUTATION_TIME + TURN_TIME - TAKE_OFF_TIME);

        findPointAtTime(start_time,  n, step_time_s, lat_ref, lon_ref, lat_step, lon_step, lat_start_, lon_start_, alt_start_);
        findPointAtTime(return_time, n, step_time_s, lat_ref, lon_ref, lat_step, lon_step, lat_, lon_, alt_);
    }

    // Walk along the path and set (lat, lon, alt) at the first step reached after target_time
    void findPointAtTime(double target_time, int n, double step_time_s,
                         double lat_ref, double lon_ref, double lat_step, double lon_step,
                         double& lat, double& lon, double& alt)
    {
        ros::Duration elapsed;
        for (int i = 1; i <= n; i++)
        {
            elapsed += ros::Duration(step_time_s);
            if (elapsed >= ros::Duration(target_time))
            {
                std::cout << " The time to reach the waypoint is:" << elapsed << std::endl;
                lat = lat_ref + lat_step * i;
                lon = lon_ref + lon_step * i;
                alt = ALTITUDE;
                break;
            }
        }
        std::cout << "The total time to fly is: " << elapsed
                  << ", The detection time is: " << target_time << std::endl;
    }

    ros::NodeHandle nh_;
    actionlib::SimpleActionServer<BT_ROS_Node::findreturnwaypointAction> as_;
    std::string action_name_;
    BT_ROS_Node::findreturnwaypointFeedback feedback_;
    BT_ROS_Node::findreturnwaypointResult result_;

    ros::Subscriber conflictTimeSub_;
    ros::Publisher returnTrajPub_;

    int detection_time_ = 0;
    double lat_start_ = 0, lon_start_ = 0, alt_start_ = 0;  // start of the maneuver
    double lat_ = 0, lon_ = 0, alt_ = 0;                    // return waypoint
    double north_ = 0, east_ = 0, down_ = 0;                // return waypoint in NED
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "findreturnwaypoint");
    findreturnwaypointAction server(ros::this_node::getName());
    ros::spin();
    return 0;
}