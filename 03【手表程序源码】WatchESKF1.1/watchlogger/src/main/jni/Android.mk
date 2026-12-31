LOCAL_PATH := $(call my-dir)
include $(CLEAR_VARS)
LOCAL_MODULE := eskf
LOCAL_SRC_FILES := engine4.cpp core/kf-gins/insmech.cpp watch.cpp
LOCAL_C_INCLUDES := $(LOCAL_PATH)/core $(LOCAL_PATH)/core/kf-gins
LOCAL_CPPFLAGS := -std=c++17 -O2 -DNDEBUG -DEIGEN_INITIALIZE_MATRICES_BY_ZERO -fexceptions
include $(BUILD_SHARED_LIBRARY)
