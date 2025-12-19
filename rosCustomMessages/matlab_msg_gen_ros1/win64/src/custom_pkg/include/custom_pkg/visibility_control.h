#ifndef CUSTOM_PKG__VISIBILITY_CONTROL_H_
#define CUSTOM_PKG__VISIBILITY_CONTROL_H_
#if defined _WIN32 || defined __CYGWIN__
  #ifdef __GNUC__
    #define CUSTOM_PKG_EXPORT __attribute__ ((dllexport))
    #define CUSTOM_PKG_IMPORT __attribute__ ((dllimport))
  #else
    #define CUSTOM_PKG_EXPORT __declspec(dllexport)
    #define CUSTOM_PKG_IMPORT __declspec(dllimport)
  #endif
  #ifdef CUSTOM_PKG_BUILDING_LIBRARY
    #define CUSTOM_PKG_PUBLIC CUSTOM_PKG_EXPORT
  #else
    #define CUSTOM_PKG_PUBLIC CUSTOM_PKG_IMPORT
  #endif
  #define CUSTOM_PKG_PUBLIC_TYPE CUSTOM_PKG_PUBLIC
  #define CUSTOM_PKG_LOCAL
#else
  #define CUSTOM_PKG_EXPORT __attribute__ ((visibility("default")))
  #define CUSTOM_PKG_IMPORT
  #if __GNUC__ >= 4
    #define CUSTOM_PKG_PUBLIC __attribute__ ((visibility("default")))
    #define CUSTOM_PKG_LOCAL  __attribute__ ((visibility("hidden")))
  #else
    #define CUSTOM_PKG_PUBLIC
    #define CUSTOM_PKG_LOCAL
  #endif
  #define CUSTOM_PKG_PUBLIC_TYPE
#endif
#endif  // CUSTOM_PKG__VISIBILITY_CONTROL_H_
// Generated 03-Dec-2024 17:52:30
// Copyright 2019-2020 The MathWorks, Inc.
