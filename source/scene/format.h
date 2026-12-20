#pragma once

// Shared by .scene and .prefab files. File depth includes the root scene.
#define SCENE_FORMAT_VERSION 1
#define SCENE_MAX_FILE_DEPTH 64
#define SCENE_MAX_BLOCK_DEPTH 64
#define SCENE_MAX_RESOURCE_DEPTH 64
#define SCENE_MAX_VFOV_DEGREES 180

// Minimum direct children in a World or Group. Override with /DSCENE_BVH_MIN_OBJECTS=N.
#ifndef SCENE_BVH_MIN_OBJECTS
#define SCENE_BVH_MIN_OBJECTS 32
#endif
