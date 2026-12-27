#[compute]

#version 450

#VERSION_DEFINES

#define FFX_FSR2_THREAD_GROUP_WIDTH 8
#define FFX_FSR2_THREAD_GROUP_HEIGHT 8
#define FFX_FSR2_OPTION_GODOT_MOTION_TILE 1

#include "../motion_vector_inc.glsl"
#include "thirdparty/amd-fsr2/shaders/ffx_fsr2_depth_clip_pass.glsl"
