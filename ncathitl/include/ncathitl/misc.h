//
// Created by agentfly on 11.04.22.
//

#ifndef SRC_MISC_H
#define SRC_MISC_H

#include <tf2/LinearMath/Vector3.h>

static const int VALID_DECIMAL_DIGITS_IN_M = 0;
static const int COORDINATES_CART_VALID_DECIMAL_DIGITS = VALID_DECIMAL_DIGITS_IN_M + 2;
static const double EARTH_SPHERE_RADIUS_M = 6371009;
//static const double INTERIM_WPT_DISTANCE_M = 150;
static const double INTERIM_WPT_DISTANCE_M = 116.712;
//static const double INTERIM_WPT_DISTANCE_M = 77.8068;

#define DEG_TO_RAD (M_PI / 180)
#define COORDINATES_CART_EXP (pow(10, COORDINATES_CART_VALID_DECIMAL_DIGITS))

namespace misc {
    static int getAircraftIdNumber(const std::string& aircraft_id){
        std::string delimiter = "_";
        size_t last = 0;
        size_t next = 0;
        while ((next = aircraft_id.find(delimiter, last)) != std::string::npos) {
            last = next + 1;
        }

        return std::stoi(aircraft_id.substr(last));
    }

    static double roundByExp(double num, double exp) {
        if (iszero(exp)) {
            return 0;
        }
        return round(num * exp) / exp;
    }

    static double adjustCoordinateCart(double cart) {
        return roundByExp(cart, COORDINATES_CART_EXP);
    }

    static tf2::Vector3 getCartCoordsFromGpsDeg(double longitude_deg, double latitude_deg, double altitude_m) {
        double cos_lat = cos(latitude_deg * DEG_TO_RAD);
        double sin_lat = sin(latitude_deg * DEG_TO_RAD);
        double cos_lon = cos(longitude_deg * DEG_TO_RAD);
        double sin_lon = sin(longitude_deg * DEG_TO_RAD);

        return tf2::Vector3{adjustCoordinateCart((EARTH_SPHERE_RADIUS_M * altitude_m) * cos_lat * cos_lon),
                            adjustCoordinateCart((EARTH_SPHERE_RADIUS_M * altitude_m) * cos_lat * sin_lon),
                            adjustCoordinateCart((EARTH_SPHERE_RADIUS_M * altitude_m) * sin_lat)};
    }
struct param {
    float point1, point2;
    double distance;
    };
    typedef struct param Struct;
    static double countHorizontalDistanceTo(double first_lon_deg, double first_lat_deg, double second_lon_deg, double second_lat_deg, double alt_m) {
        Struct s;
        auto first = getCartCoordsFromGpsDeg(first_lon_deg, first_lat_deg, alt_m);
        auto second = getCartCoordsFromGpsDeg(second_lon_deg, second_lat_deg, alt_m);
        double angle = first.angle(second);
        //s.point1=first;
         std::cout<<first<<second<<std::endl;
         double distance=angle * (EARTH_SPHERE_RADIUS_M + alt_m);
        return distance;
    }
}

#endif //SRC_MISC_H
