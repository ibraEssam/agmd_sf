#ifndef AGMD_SF__VISIBILITY_CONTROL_H_
#define AGMD_SF__VISIBILITY_CONTROL_H_

// This logic was borrowed (then namespaced) from the examples on the gcc wiki:
//     https://gcc.gnu.org/wiki/Visibility

#if defined _WIN32 || defined __CYGWIN__
  #ifdef __GNUC__
    #define AGMD_SF_EXPORT __attribute__ ((dllexport))
    #define AGMD_SF_IMPORT __attribute__ ((dllimport))
  #else
    #define AGMD_SF_EXPORT __declspec(dllexport)
    #define AGMD_SF_IMPORT __declspec(dllimport)
  #endif
  #ifdef AGMD_SF_BUILDING_LIBRARY
    #define AGMD_SF_PUBLIC AGMD_SF_EXPORT
  #else
    #define AGMD_SF_PUBLIC AGMD_SF_IMPORT
  #endif
  #define AGMD_SF_PUBLIC_TYPE AGMD_SF_PUBLIC
  #define AGMD_SF_LOCAL
#else
  #define AGMD_SF_EXPORT __attribute__ ((visibility("default")))
  #define AGMD_SF_IMPORT
  #if __GNUC__ >= 4
    #define AGMD_SF_PUBLIC __attribute__ ((visibility("default")))
    #define AGMD_SF_LOCAL  __attribute__ ((visibility("hidden")))
  #else
    #define AGMD_SF_PUBLIC
    #define AGMD_SF_LOCAL
  #endif
  #define AGMD_SF_PUBLIC_TYPE
#endif

#endif  // AGMD_SF__VISIBILITY_CONTROL_H_
