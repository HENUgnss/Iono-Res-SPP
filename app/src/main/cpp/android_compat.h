/*------------------------------------------------------------------------------
 * android_compat.h : Android platform compatibility definitions
 *-----------------------------------------------------------------------------*/
#ifndef ANDROID_COMPAT_H
#define ANDROID_COMPAT_H

#ifdef ANDROID
// Android-specific definitions.
#define _POSIX_C_SOURCE 200809L

// Make POSIX functions from unistd.h available.
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

// File-path separator.
#define PATH_SEP '/'

// Time support; Android uses standard POSIX time.
#include <time.h>
#include <sys/time.h>

// File operations.
#include <unistd.h>
#include <fcntl.h>
#include <sys/stat.h>

// Thread support through pthread.
#include <pthread.h>

// Math library.
#include <math.h>

// String operations.
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

// Ensure that Windows-specific macros are undefined.
#undef WIN32
#undef _WIN32
#undef WIN_DLL

#endif // ANDROID

#endif // ANDROID_COMPAT_H
