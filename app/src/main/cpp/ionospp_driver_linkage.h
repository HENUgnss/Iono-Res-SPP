#ifndef IONOSPP_DRIVER_LINKAGE_H
#define IONOSPP_DRIVER_LINKAGE_H

// The Android JNI driver and C++ solvers share one state. The legacy driver
// and the standalone Toolbox continue to own private translation-unit state.
#ifdef IONOSPP_ANDROID_CPP_SOLVER
#ifdef __cplusplus
#define IONOSPP_DRIVER_API extern "C"
#else
#define IONOSPP_DRIVER_API extern
#endif
#ifdef IONOSPP_DRIVER_IMPLEMENTATION
#define IONOSPP_DRIVER_VAR
#define IONOSPP_DRIVER_INIT(value) = value
#else
#define IONOSPP_DRIVER_VAR extern
#define IONOSPP_DRIVER_INIT(value)
#endif
#else
#define IONOSPP_DRIVER_API static
#define IONOSPP_DRIVER_VAR static
#define IONOSPP_DRIVER_INIT(value) = value
#endif

#endif
