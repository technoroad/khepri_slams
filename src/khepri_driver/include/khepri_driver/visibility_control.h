#ifndef khepri_DRIVER__VISIBILITY_CONTROL_H_
#define khepri_DRIVER__VISIBILITY_CONTROL_H_

// This logic was borrowed (then namespaced) from the examples on the gcc wiki:
//     https://gcc.gnu.org/wiki/Visibility

#if defined _WIN32 || defined __CYGWIN__
#ifdef __GNUC__
#define khepri_DRIVER_EXPORT __attribute__((dllexport))
#define khepri_DRIVER_IMPORT __attribute__((dllimport))
#else
#define khepri_DRIVER_EXPORT __declspec(dllexport)
#define khepri_DRIVER_IMPORT __declspec(dllimport)
#endif
#ifdef khepri_DRIVER_BUILDING_LIBRARY
#define khepri_DRIVER_PUBLIC khepri_DRIVER_EXPORT
#else
#define khepri_DRIVER_PUBLIC khepri_DRIVER_IMPORT
#endif
#define khepri_DRIVER_PUBLIC_TYPE khepri_DRIVER_PUBLIC
#define khepri_DRIVER_LOCAL
#else
#define khepri_DRIVER_EXPORT __attribute__((visibility("default")))
#define khepri_DRIVER_IMPORT
#if __GNUC__ >= 4
#define khepri_DRIVER_PUBLIC __attribute__((visibility("default")))
#define khepri_DRIVER_LOCAL __attribute__((visibility("hidden")))
#else
#define khepri_DRIVER_PUBLIC
#define khepri_DRIVER_LOCAL
#endif
#define khepri_DRIVER_PUBLIC_TYPE
#endif

#endif  // khepri_DRIVER__VISIBILITY_CONTROL_H_
