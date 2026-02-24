#pragma once
#include <array>
#include <cmath>
namespace agmd_sf {
    /**
     * @brief Converts latitude, longitude, and altitude to ECEF (Earth-Centered Earth-Fixed) coordinates.
     * 
     * @param lat Latitude in degrees
     * @param lon Longitude in degrees
     * @param alt Altitude in meters
     * @return std::array<double, 3> ECEF coordinates (x, y, z) in meters
     */
    static inline std::array<double, 3> llatoecef(double lat, double lon, double alt){
        constexpr double a = 6378137.0; // Semi-major axis
        constexpr double e2 = 6.69437999014e-3; // Square of eccentricity

        const double lat_rad = lat * M_PI / 180.0;
        const double lon_rad = lon * M_PI / 180.0;

        const double N = a / sqrt(1 - e2 * sin(lat_rad) * sin(lat_rad));

        const double x = (N + alt) * cos(lat_rad) * cos(lon_rad);
        const double y = (N + alt) * cos(lat_rad) * sin(lon_rad);
        const double z = (N * (1 - e2) + alt) * sin(lat_rad);

        return {x, y, z};
    }
}