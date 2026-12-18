// Created by: Negasa Yahi
// PSU: separation task allocation and conflict identification

#include <ros/ros.h>
#include <std_msgs/Int16.h>
#include <geometry_msgs/Point.h>
#include "BT_ROS_Node/contract.h"
#include <cmath>
#include <iostream>
#include <string>

namespace
{
const double ALTITUDE = 1097.28;          // m (3600 ft)
const double REF_LAT  = 33.8096694;       // ownship reference point
const double REF_LON  = -84.39515;
const double V1 = 15, V2 = 17;            // m/s, relative speed = V1 - V2

// WGS-84 ellipsoid
const double WGS84_A    = 6378137.0;        // semi-major axis, m
const double WGS84_B    = 6356752.314245;   // semi-minor axis, m
const double WGS84_E_SQ = 1 - std::pow(WGS84_B / WGS84_A, 2);  // eccentricity squared

struct Position { double x, y; };
struct Vector   { double x, y; };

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

// GPS point -> (north, east) relative to a reference point at ALTITUDE
Position gpsToNorthEast(double lat, double lon, double lat0, double lon0)
{
    double x, y, z, north, east, down;
    gpsToEcef(lat, lon, ALTITUDE, x, y, z);
    ecefToNed(x, y, z, lat0, lon0, ALTITUDE, north, east, down);
    return {north, east};
}

// Angle of the relative displacement, shifted by 180 deg, in [0, 360]
double getRelativeAngle(const Vector& d)
{
    return std::atan2(d.y, d.x) * 180 / M_PI + 180;
}
}  // namespace

class PSU
{
public:
    explicit PSU(ros::NodeHandle* nh)
    {
        contract_pub_  = nh->advertise<BT_ROS_Node::contract>("sep1TaskContract", 10);
        contract_pub1_ = nh->advertise<BT_ROS_Node::contract>("sep1TaskContract1", 10);
        detected_sub_  = nh->subscribe("conflict_notify", 10, &PSU::conflictCB, this);
        endpoint_sub1_ = nh->subscribe("state1", 1, &PSU::endpointCB1, this);
        endpoint_sub2_ = nh->subscribe("state2", 1, &PSU::endpointCB2, this);
        endpoint_sub3_ = nh->subscribe("state3", 1, &PSU::endpointCB3, this);
    }

private:
    void endpointCB1(const geometry_msgs::Point::ConstPtr& msg) { endpoint1_ = *msg; }
    void endpointCB2(const geometry_msgs::Point::ConstPtr& msg) { endpoint2_ = *msg; }
    void endpointCB3(const geometry_msgs::Point::ConstPtr& msg) { endpoint3_ = *msg; }

    // React only when the detection value changes: 1 = level-1 conflict, 2 = classify and assign
    void conflictCB(const std_msgs::Int16::ConstPtr& msg)
    {
        if (prev_detected_ == msg->data)
            return;
        prev_detected_ = msg->data;

        if (msg->data == 1)
        {
            winnerindex_ = 0;
            publishContract(contract_pub_);
            taskindex_++;
        }
        else if (msg->data == 2)
        {
            identifyConflict();
            publishContract(contract_pub1_);
        }
    }

    // Classify the encounter from the relative geometry and pick the responsible UAV
    void identifyConflict()
    {
        Position ownship  = gpsToNorthEast(endpoint1_.x, endpoint1_.y, REF_LAT, REF_LON);
        Position intruder = gpsToNorthEast(endpoint3_.x, endpoint3_.y, endpoint2_.x, endpoint2_.y);

        Vector rel = {intruder.x - ownship.x, intruder.y - ownship.y};
        double theta = getRelativeAngle(rel);
        double speed = V1 - V2;
        int angle = static_cast<int>(theta);

        std::string conflictType;
        if (angle <= 45 || (angle >= 315 && angle <= 360))
        {
            conflictType = "The same path conflict";
        }
        else if (angle <= 134)
        {
            conflictType = "Right Converging conflict";
            winnerindex_ = 2;
            encounterType_ = 1;
        }
        else if (angle <= 224)
        {
            conflictType = "Head-on conflict";
            winnerindex_ = 2;
            encounterType_ = 2;
        }
        else
        {
            conflictType = "Left Converging conflict";
            winnerindex_ = 1;
            encounterType_ = 1;
        }

        std::cout << "Conflict type: " << conflictType << std::endl;
        std::cout << "Relative displacement vector: (" << rel.x << ", " << rel.y << ")\n";
        std::cout << "Relative angle from ownship's perspective: " << theta << " degrees\n";

        // Overtaking refinement
        if (speed > 0 && theta >= 0 && theta < 45)
        {
            std::cout << "Intruder is taking-over ownship" << std::endl;
            winnerindex_ = 1;
            encounterType_ = 0;
        }
        else if (speed < 0 && theta >= 315 && theta < 360)
        {
            std::cout << "Intruder is being taken-over by ownship" << std::endl;
            winnerindex_ = 2;
            encounterType_ = 0;
        }
    }

    void publishContract(ros::Publisher& pub)
    {
        BT_ROS_Node::contract roc;
        roc.level  = 1;   // NOTE: encounterType_ is not sent; agents read level as the conflict type
        roc.winner = winnerindex_ + 1;
        roc.taskID = taskindex_;
        ROS_INFO("The responsible UAV is agent ID: [%d] for task %d", roc.winner, roc.taskID);

        while (pub.getNumSubscribers() < 1) {}   // wait for a subscriber
        pub.publish(roc);
    }

    ros::Subscriber detected_sub_;
    ros::Subscriber endpoint_sub1_, endpoint_sub2_, endpoint_sub3_;
    ros::Publisher contract_pub_, contract_pub1_;

    geometry_msgs::Point endpoint1_, endpoint2_, endpoint3_;
    int prev_detected_ = 0;
    int taskindex_ = 0;
    int winnerindex_ = 0;
    int encounterType_ = 0;  // 0 = overtaking, 1 = converging, 2 = head-on
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "PSU");
    ros::NodeHandle nh;
    PSU psu(&nh);
    ros::spin();
    return 0;
}