# CMakeList.txt : CMake project for PhysXSharpNative, include source and define
# project specific logic here.
#
cmake_minimum_required (VERSION 3.8)

if (UNIX AND NOT APPLE)
	set(LINUX TRUE)
	set(LINUX_AARCH64 FALSE)
	message(STATUS ">>> Linux")
endif(UNIX AND NOT APPLE)

if(LINUX_AARCH64)
	message(STATUS ">>> Linux AARCH64")
endif(LINUX_AARCH64)

if (APPLE)
	set(MACOS TRUE)
	message(STATUS ">>> Apple")
endif(APPLE)

if (MSVC)
	set(WIN TRUE)
	message(STATUS ">>> Windows")
endif (MSVC)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(THREADS_PREFER_PTHREAD_FLAG ON)

find_package(Threads REQUIRED)

if (NOT PHYSX_SDK)
	set(PHYSX_SDK "../../PhysX")
endif ()

if (EXISTS "${PHYSX_SDK}/PhysX_3.4/Include")
	# --- physx 3.4 (the version the Linux server runs)
	message(STATUS ">>> PhysX 3.4 headers: ${PHYSX_SDK}")
	include_directories("${PHYSX_SDK}/PxShared/include")
	include_directories("${PHYSX_SDK}/PhysX_3.4/Include")
else ()
	# --- physx 4.1
	include_directories("${PHYSX_SDK}/pxshared/include")
	include_directories("${PHYSX_SDK}/physx/include")
endif ()

if (MACOS)
	# PHYSX_MACOS_LIBS: static PhysX 3.4 libraries built from source (build-macos.sh, arm64);
	# without it the old x86_64 prebuilt set.
	if (PHYSX_MACOS_LIBS)
		link_directories(${PHYSX_MACOS_LIBS})
	else ()
		link_directories("../../Prebuilt/physx3.4_osx64/libChecked/Release")
	endif ()
endif (MACOS)

if (WIN)
    link_directories("../../Prebuilt/physx4.1_win64/")

    link_libraries(

    	# --- physx 3.4

		# PhysX3CharacterKinematicPROFILE_x64.dll
		# PhysX3CommonPROFILE_x64.dll
		# PhysX3CookingPROFILE_x64.dll
		# PhysX3PROFILE_x64.dll

		# PxFoundationPROFILE_x64.lib
		# PxPvdSDKPROFILE_x64.lib

		# LowLevelPROFILE.lib
		# LowLevelAABBPROFILE.lib
		# LowLevelClothPROFILE.lib
		# LowLevelDynamicsPROFILE.lib
		# LowLevelParticlesPROFILE.lib
		# PhysX3ExtensionsPROFILE.lib
		# PhysX3VehiclePROFILE.lib
		# SceneQueryPROFILE.lib
		# SimulationControllerPROFILE.lib

		# PsFastXmlPROFILE_x64.lib
		# PxTaskPROFILE_x64.lib


		PhysXFoundation_64.dll
		PhysXCommon_64.dll
		PhysXCooking_64.dll
		PhysX_64.dll

		LowLevel_static_64.lib
		LowLevelAABB_static_64.lib
		LowLevelDynamics_static_64.lib
		PhysX_64.lib
		PhysXCharacterKinematic_static_64.lib
		PhysXCommon_64.lib
		PhysXCooking_64.lib
		PhysXExtensions_static_64.lib
		PhysXFoundation_64.lib
		PhysXPvdSDK_static_64.lib
		PhysXTask_static_64.lib
		PhysXVehicle_static_64.lib
		SceneQuery_static_64.lib
		SimulationController_static_64.lib
	)

endif (WIN)

if (LINUX)
	if(LINUX_AARCH64)
		link_directories("../../Prebuilt/physx3.4_linux_aarch64/release/lib/")
		link_directories("../../Prebuilt/physx3.4_linux_aarch64/release/bin/")

		link_libraries(

			libPhysXCommon_64.so
			libPhysXCooking_64.so
			libPhysX_64.so

			libPhysXFoundation_64.so


			libPhysX_static_64.a

			libPhysXCharacterKinematic_static_64.a
			libPhysXCommon_static_64.a
			libPhysXCooking_static_64.a
			libPhysXExtensions_static_64.a

			libPhysXFoundation_static_64.a
			libPhysXPvdSDK_static_64.a
			libPhysXVehicle_static_64.a

			Threads::Threads
		)
	else()
		link_directories("../../Prebuilt/physx3.4_linux64/release/lib/")
		link_directories("../../Prebuilt/physx3.4_linux64/release/bin/")

		link_libraries(

			libPhysX3CharacterKinematic_x64.so
			libPhysX3Common_x64.so
			libPhysX3Cooking_x64.so
			libPhysX3_x64.so	

			libPxFoundation_x64.so
			libPxPvdSDK_x64.so

			libLowLevel.a
			libLowLevelAABB.a
			libLowLevelCloth.a
			libLowLevelDynamics.a
			libLowLevelParticles.a
			libPhysX3Extensions.a
			libPhysX3Vehicle.a
			libSceneQuery.a
			libSimulationController.a

			libPsFastXml.a
			libPxTask.a

			Threads::Threads
		)
	endif (LINUX_AARCH64)

endif (LINUX)

add_library (PhysXSharpNative SHARED "PhysXSharpNative.cpp" "PhysXSharpNative.h")


if (LINUX)
	if(LINUX_AARCH64)
		target_link_libraries(PhysXSharpNative
		    
		    libPhysXCommon_64.so
			libPhysXCooking_64.so
			libPhysX_64.so

			libPhysXFoundation_64.so


			libPhysX_static_64.a

			libPhysXCharacterKinematic_static_64.a
			libPhysXCommon_static_64.a
			libPhysXCooking_static_64.a
			libPhysXExtensions_static_64.a

			libPhysXFoundation_static_64.a
			libPhysXPvdSDK_static_64.a
			libPhysXVehicle_static_64.a

			Threads::Threads
			
			${CMAKE_DL_LIBS}
		)
	else()
		target_link_libraries(PhysXSharpNative
		    
		    libPhysX3CharacterKinematic_x64.so
			libPhysX3Common_x64.so
			libPhysX3Cooking_x64.so
			libPhysX3_x64.so	

			libPxFoundation_x64.so
			libPxPvdSDK_x64.so

			libLowLevel.a
			libLowLevelAABB.a
			libLowLevelCloth.a
			libLowLevelDynamics.a
			libLowLevelParticles.a
			libPhysX3Extensions.a
			libPhysX3Vehicle.a
			libSceneQuery.a
			libSimulationController.a

			libPsFastXml.a
			libPxTask.a
			
			Threads::Threads

			${CMAKE_DL_LIBS}
		)
	endif (LINUX_AARCH64)
endif (LINUX)

if (MACOS)
	target_link_libraries(PhysXSharpNative
	    
	    libPhysX3CharacterKinematic.a
		libPhysX3Common.a
		libPhysX3Cooking.a
		libPhysX3.a

		libPxFoundation.a
		libPxPvdSDK.a

		libLowLevel.a
		libLowLevelAABB.a
		libLowLevelCloth.a
		libLowLevelDynamics.a
		libLowLevelParticles.a
		libPhysX3Extensions.a
		libPhysX3Vehicle.a
		libSceneQuery.a
		libSimulationController.a

		libPsFastXml.a
		libPxTask.a
		
		Threads::Threads

		${CMAKE_DL_LIBS}
	)
endif (MACOS)
