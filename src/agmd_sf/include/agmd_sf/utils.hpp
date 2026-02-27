#pragma once
#include <array>
#include <cmath>
namespace agmd_sf {
// Convert degrees to radians
static inline double deg2rad(double deg) { return deg * M_PI / 180.0; }

// LLA → ECEF (WGS-84)
static std::array<double, 3> llaToEcef(double lat_deg, double lon_deg,
                                       double alt_m) {
  const double a = 6378137.0;        // WGS-84 semi-major axis (m)
  const double e2 = 6.6943799901e-3; // WGS-84 first eccentricity squared

  const double lat = deg2rad(lat_deg);
  const double lon = deg2rad(lon_deg);

  const double N = a / std::sqrt(1.0 - e2 * std::sin(lat) * std::sin(lat));

  return {(N + alt_m) * std::cos(lat) * std::cos(lon),
          (N + alt_m) * std::cos(lat) * std::sin(lon),
          (N * (1.0 - e2) + alt_m) * std::sin(lat)};
}

// ECEF-relative → local ENU
// ref_lat/lon: the reference point's latitude and longitude (degrees)
// dx, dy, dz:  ECEF position minus ECEF reference position
static std::array<double, 3> ecefDeltaToEnu(double ref_lat_deg,
                                            double ref_lon_deg, double dx,
                                            double dy, double dz) {
  const double lat = deg2rad(ref_lat_deg);
  const double lon = deg2rad(ref_lon_deg);

  const double sinLat = std::sin(lat), cosLat = std::cos(lat);
  const double sinLon = std::sin(lon), cosLon = std::cos(lon);

  // Rotation matrix from ECEF-delta to ENU (3×3, row-major):
  //   East  = [-sinLon,           cosLon,          0      ]
  //   North = [-sinLat*cosLon,   -sinLat*sinLon,   cosLat ]
  //   Up    = [ cosLat*cosLon,    cosLat*sinLon,   sinLat ]
  const double e = -sinLon * dx + cosLon * dy;
  const double n = -sinLat * cosLon * dx - sinLat * sinLon * dy + cosLat * dz;
  const double u = cosLat * cosLon * dx + cosLat * sinLon * dy + sinLat * dz;

  return {e, n, u};
}
} // namespace agmd_sf