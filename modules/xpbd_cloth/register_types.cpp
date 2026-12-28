/**************************************************************************/
/*  register_types.cpp                                                    */
/**************************************************************************/
/*  Part of the Abavel XPBD Cloth Godot 4.8 module.                       */
/**************************************************************************/

#include "register_types.h"

#include "xpbd_cloth_data.h"
#include "xpbd_cloth_simulator_3d.h"
#include "xpbd_hair_simulator_3d.h"

#include "core/object/class_db.h"

void initialize_xpbd_cloth_module(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
		return;
	}

	GDREGISTER_CLASS(XPBDClothData);
	GDREGISTER_CLASS(XPBDClothSimulator3D);
	GDREGISTER_CLASS(XPBDHairSimulator3D);
}

void uninitialize_xpbd_cloth_module(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SCENE) {
		return;
	}
}
