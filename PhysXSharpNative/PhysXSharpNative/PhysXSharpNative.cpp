// PhysXSharpNative.cpp : the flat C API behind Iterum.PhysX (IPhysicsAPI). Every EXPORT keeps the signature the
// managed binding calls; handles are opaque 64-bit refs.

#include "PhysXSharpNative.h"
#include <atomic>
#include <cstdlib>
#include <mutex>
#include <string>
#include <unordered_map>

using namespace std;
using namespace physx;

#define PHYSXSHARP_NATIVE_VERSION "v1.9.9.3.0 thread-safe registries, inline scene stepping"

static void logError(const string& message)
{
	if (debugLogError) debugLogError(message.c_str());
}

static void unknownRef(const char* where, const char* what, uint64_t ref)
{
	logError(string("PhysXSharpNative ") + where + ": unknown " + what + " " + to_string(ref));
}

// Registry of shared objects (geometry, meshes, materials, query buffers, scenes) by sequential ref.
// The server's map threads read it all the time (createRigidDynamic, sceneOverlap, sceneRaycast, every per-body call
// through its scene) while another map thread may add to it (a mine's sphere, an AI's query buffers, a station's
// meshes): reads take no lock, writers take a mutex. Refs are never reused; a page of slots is allocated on demand.
// Static storage only: the page directory relies on its zero initialisation (and stays untouched until used).
template <typename T>
class RefTable
{
	static const uint64_t PageBits = 10;
	static const uint64_t PageSize = 1ull << PageBits;
	static const uint64_t MaxPages = 1ull << 16; // 67M refs of a kind

	std::atomic<std::atomic<T*>*> pages[MaxPages];
	std::mutex writeLock;
	uint64_t next = 0;

	std::atomic<T*>* page(uint64_t ref) const
	{
		const uint64_t index = ref >> PageBits;
		return index < MaxPages ? pages[index].load(std::memory_order_acquire) : nullptr;
	}

public:
	uint64_t add(T* value)
	{
		std::lock_guard<std::mutex> lock(writeLock);
		const uint64_t ref = next++;
		const uint64_t index = ref >> PageBits;
		if (index >= MaxPages)
		{
			logError("PhysXSharpNative: registry is full");
			return ref;
		}
		std::atomic<T*>* slots = pages[index].load(std::memory_order_relaxed);
		if (!slots)
		{
			slots = new std::atomic<T*>[PageSize];
			for (uint64_t i = 0; i < PageSize; i++) slots[i].store(nullptr, std::memory_order_relaxed);
			pages[index].store(slots, std::memory_order_release);
		}
		slots[ref & (PageSize - 1)].store(value, std::memory_order_release);
		return ref;
	}

	T* get(uint64_t ref) const
	{
		std::atomic<T*>* slots = page(ref);
		return slots ? slots[ref & (PageSize - 1)].load(std::memory_order_acquire) : nullptr;
	}

	// Takes the value out; the caller releases it.
	T* remove(uint64_t ref)
	{
		std::lock_guard<std::mutex> lock(writeLock);
		std::atomic<T*>* slots = page(ref);
		return slots ? slots[ref & (PageSize - 1)].exchange(nullptr, std::memory_order_acq_rel) : nullptr;
	}
};

struct ControllerData
{
	PxController* controller;
	PxVec3 direction;
	PxControllerCollisionFlags flags;
};

// One scene and its actors. The dynamics map is touched only by the thread that owns the scene (the server's map
// thread): create, destroy, every per-body call and the step.
struct SceneData
{
	PxScene* scene = nullptr;
	PxControllerManager* controllers = nullptr;
	ContactReport report;
	unordered_map<uint64_t, PxRigidDynamic*> dynamics;

	SceneData(ContactReportCallbackFunc func, TriggerReportCallbackFunc triggerFunc) : report(func, triggerFunc) {}
};

static RefTable<SceneData> gScenes;
static RefTable<PxGeometryHolder> gGeometries;
static RefTable<PxConvexMesh> gConvexMeshes;
static RefTable<PxTriangleMesh> gTriangleMeshes;
static RefTable<PxMaterial> gMaterials;
static RefTable<PxHitOverlapBuffer> gOverlapBuffers;
static RefTable<PxHitRaycastBuffer> gRaycastBuffers;

// Actor refs (rigid bodies, statics, terrains, characters) come from one counter: unique across scenes, so the
// statics, terrains and characters (looked up by ref alone) never collide, and a ref names one actor in its scene.
static std::atomic<uint64_t> gActorRefs(0);
static uint64_t nextActorRef() { return gActorRefs.fetch_add(1, std::memory_order_relaxed); }

// Actors looked up by ref alone: rare (the server makes none of them), so one mutex.
static std::mutex gActorsLock;
static unordered_map<uint64_t, PxRigidStatic*> gStatics;
static unordered_map<uint64_t, PxRigidStatic*> gTerrains;
static unordered_map<uint64_t, ControllerData*> gControllers;

// Cooking parameters are global state of PxCooking: one cook at a time.
static std::mutex gCookingLock;

template <typename Map>
static typename Map::mapped_type findLocked(Map& map, uint64_t ref)
{
	std::lock_guard<std::mutex> lock(gActorsLock);
	const auto it = map.find(ref);
	return it == map.end() ? nullptr : it->second;
}

template <typename Map>
static typename Map::mapped_type takeLocked(Map& map, uint64_t ref)
{
	std::lock_guard<std::mutex> lock(gActorsLock);
	const auto it = map.find(ref);
	if (it == map.end()) return nullptr;
	const auto value = it->second;
	map.erase(it);
	return value;
}

static PxRigidDynamic* dynamicOf(uint64_t refScene, uint64_t ref)
{
	SceneData* scene = gScenes.get(refScene);
	if (!scene) return nullptr;
	const auto it = scene->dynamics.find(ref);
	return it == scene->dynamics.end() ? nullptr : it->second;
}

// Global
PxPhysics* gPhysics = nullptr;
PxFoundation* gFoundation = nullptr;
PxCooking* gCooking = nullptr;
PxDefaultAllocator gAllocator;
PxPvd* gPvd = nullptr;
PxDefaultCpuDispatcher*	gDispatcher = nullptr;

std::shared_ptr<ErrorCallback> gErrorCallback;


/// CHARACTERS
EXPORT void characterUpdate(uint64_t ref, float elapsed, float minDist)
{
	ControllerData* data = findLocked(gControllers, ref);
	if (!data) return unknownRef("characterUpdate", "character", ref);
	data->flags = data->controller->move(data->direction, minDist, elapsed, PxControllerFilters());
}


EXPORT void charactersUpdate(uint64_t refScene, float elapsed, float minDist)
{
	SceneData* scene = gScenes.get(refScene);
	if (!scene) return unknownRef("charactersUpdate", "scene", refScene);

	const auto controllers = scene->controllers;
	for (PxU32 i = 0; i < controllers->getNbControllers(); i++)
	{
		const auto controller = controllers->getController(i);
		const auto data = static_cast<ControllerData*>(controller->getUserData());
		if (data) data->flags = controller->move(data->direction, minDist, elapsed, PxControllerFilters());
	}
}


EXPORT void setControllerDirection(uint64_t ref, APIVec3 dir)
{
	if (ControllerData* data = findLocked(gControllers, ref)) data->direction = ToPxVec3(dir);
}

EXPORT void setControllerHeight(uint64_t ref, PxReal height)
{
	if (ControllerData* data = findLocked(gControllers, ref)) data->controller->resize(height);
}

static bool controllerFlag(uint64_t ref, PxControllerCollisionFlag::Enum flag)
{
	ControllerData* data = findLocked(gControllers, ref);
	return data && data->flags.isSet(flag);
}

EXPORT bool isControllerCollisionUp(uint64_t ref) { return controllerFlag(ref, PxControllerCollisionFlag::eCOLLISION_UP); }
EXPORT bool isControllerCollisionDown(uint64_t ref) { return controllerFlag(ref, PxControllerCollisionFlag::eCOLLISION_DOWN); }
EXPORT bool isControllerCollisionSides(uint64_t ref) { return controllerFlag(ref, PxControllerCollisionFlag::eCOLLISION_SIDES); }
EXPORT bool isControllerMovingUp(uint64_t ref) {
	ControllerData* data = findLocked(gControllers, ref);
	if (!data) return false;
	PxControllerState state;
	data->controller->getState(state);
	return state.isMovingUp;
}



////
////// OVERLAPS
EXPORT uint64_t createOverlapBuffer(uint32_t max)
{
	if (max <= 100) return gOverlapBuffers.add(new OverlapBufferN<100>(max));
	if (max <= 1000) return gOverlapBuffers.add(new OverlapBufferN<1000>(max));
	if (max <= 5000) return gOverlapBuffers.add(new OverlapBufferN<5000>(max));
	if (max > 15000) logError("PhysXSharpNative createOverlapBuffer: " + to_string(max) + " hits asked, 15000 given");
	return gOverlapBuffers.add(new OverlapBufferN<15000>(max > 15000 ? 15000 : max));
}

///
/// RAYCASTS
EXPORT uint64_t createRaycastBuffer(uint32_t max)
{
	if (max <= 10) return gRaycastBuffers.add(new RaycastBufferN<10>(max));
	if (max > 100) logError("PhysXSharpNative createRaycastBuffer: " + to_string(max) + " hits asked, 100 given");
	return gRaycastBuffers.add(new RaycastBufferN<100>(max > 100 ? 100 : max));
}

EXPORT void cleanupRaycastBuffer(uint64_t ref)
{
	delete gRaycastBuffers.remove(ref);
}

EXPORT void cleanupOverlapBuffer(uint64_t ref)
{
	delete gOverlapBuffers.remove(ref);
}


EXPORT int sceneRaycast(uint64_t refScene, uint64_t refRaycastBuffer, APIVec3 origin, APIVec3 unitDir, float distance, RaycastCallback callback)
{
	SceneData* scene = gScenes.get(refScene);
	PxHitRaycastBuffer* hits = gRaycastBuffers.get(refRaycastBuffer);
	if (!scene) { unknownRef("sceneRaycast", "scene", refScene); return 0; }
	if (!hits) { unknownRef("sceneRaycast", "raycast buffer", refRaycastBuffer); return 0; }

	// The buffer's hit array, with this query's own counters.
	PxHitRaycastBuffer buffer(hits->touches, hits->maxNbTouches);
	scene->scene->raycast(ToPxVec3(origin), ToPxVec3(unitDir), distance, buffer);

	for (PxU32 i = 0; i < buffer.nbTouches; ++i)
	{
		const auto& touch = buffer.touches[i];
		const auto ref = reinterpret_cast<uint64_t>(touch.actor->userData);

		callback(i, ref, touch.distance, ToVec3(touch.position), ToVec3(touch.normal));
	}

	return buffer.nbTouches;
}


EXPORT int sceneOverlap(uint64_t refScene, uint64_t refBuffer, uint64_t* refs, uint64_t refGeo, APIVec3 pos, uint32_t allDynamicStatic)
{
	SceneData* scene = gScenes.get(refScene);
	PxHitOverlapBuffer* hits = gOverlapBuffers.get(refBuffer);
	PxGeometryHolder* geometry = gGeometries.get(refGeo);
	if (!scene) { unknownRef("sceneOverlap", "scene", refScene); return 0; }
	if (!hits) { unknownRef("sceneOverlap", "overlap buffer", refBuffer); return 0; }
	if (!geometry) { unknownRef("sceneOverlap", "geometry", refGeo); return 0; }

	auto flags = PxQueryFilterData(PxQueryFlag::eDYNAMIC | PxQueryFlag::eSTATIC);
	if (allDynamicStatic == 1) flags = PxQueryFilterData(PxQueryFlag::eDYNAMIC);
	if (allDynamicStatic == 2) flags = PxQueryFilterData(PxQueryFlag::eSTATIC);

	PxHitOverlapBuffer buffer(hits->touches, hits->maxNbTouches);
	scene->scene->overlap(geometry->any(), PxTransform(ToPxVec3(pos)), buffer, flags);

	for (PxU32 i = 0; i < buffer.nbTouches; ++i)
		refs[i] = reinterpret_cast<uint64_t>(buffer.touches[i].actor->userData);

	return buffer.nbTouches;
}


EXPORT uint64_t createSphereGeometry(float radius)
{
	return gGeometries.add(new PxGeometryHolder(PxSphereGeometry(radius)));
}

EXPORT uint64_t createCapsuleGeometry(PxReal radius, PxReal halfHeight)
{
	return gGeometries.add(new PxGeometryHolder(PxCapsuleGeometry(radius, halfHeight)));
}

template<PxConvexMeshCookingType::Enum convexMeshCookingType, bool directInsertion, PxU32 gaussMapLimit>
uint64_t createConvexMesh(PxU32 numVerts, const PxVec3* verts)
{
	PxConvexMesh* convex = nullptr;
	{
		std::lock_guard<std::mutex> lock(gCookingLock);

		PxCookingParams params = gCooking->getParams();

		// Use the new (default) PxConvexMeshCookingType::eQUICKHULL
		params.convexMeshCookingType = convexMeshCookingType;

		// If the gaussMapLimit is chosen higher than the number of output vertices, no gauss map is added to the convex mesh data (here 256).
		// If the gaussMapLimit is chosen lower than the number of output vertices, a gauss map is added to the convex mesh data (here 16).
		params.gaussMapLimit = gaussMapLimit;
		gCooking->setParams(params);

		// Setup the convex mesh descriptor
		PxConvexMeshDesc desc;

		// We provide points only, therefore the PxConvexFlag::eCOMPUTE_CONVEX flag must be specified
		desc.points.data = verts;
		desc.points.count = numVerts;
		desc.points.stride = sizeof(PxVec3);
		desc.flags = PxConvexFlag::eCOMPUTE_CONVEX;

		if(directInsertion)
		{
			// Directly insert mesh into PhysX
			convex = gCooking->createConvexMesh(desc, gPhysics->getPhysicsInsertionCallback());
			PXS_ASSERT(convex)
		}
		else
		{
			// Serialize the cooked mesh into a stream.
			PxDefaultMemoryOutputStream outStream;
			bool res = gCooking->cookConvexMesh(desc, outStream);
			PX_UNUSED(res);
			PXS_ASSERT(res)

			// Create the mesh from a stream.
			PxDefaultMemoryInputData inStream(outStream.getData(), outStream.getSize());
			convex = gPhysics->createConvexMesh(inStream);
			PXS_ASSERT(convex)
		}
	}

	if (!convex) logError("PhysXSharpNative createConvexMesh: cooking failed (" + to_string(numVerts) + " points)");
	return gConvexMeshes.add(convex);
}

void createBV33TriangleMesh(const char* name, PxU32 numVertices, const PxVec3* vertices, PxU32 numTriangles, const PxU32* indices)
{
	PxTriangleMeshDesc meshDesc;
	meshDesc.points.count = numVertices;
	meshDesc.points.data = vertices;
	meshDesc.points.stride = sizeof(PxVec3);
	meshDesc.triangles.count = numTriangles;
	meshDesc.triangles.data = indices;
	meshDesc.triangles.stride = 3 * sizeof(PxU32);

	std::lock_guard<std::mutex> lock(gCookingLock);
	PxCookingParams params = gCooking->getParams();

	params.midphaseDesc = PxMeshMidPhase::eBVH33;
	params.midphaseDesc.mBVH33Desc.meshCookingHint = PxMeshCookingHint::eSIM_PERFORMANCE;

	gCooking->setParams(params);

	PxDefaultFileOutputStream outBuffer(name);

	gCooking->cookTriangleMesh(meshDesc, outBuffer);


    // Print the elapsed time for comparison
    printf("\t -----------------------------------------------\n");
    printf("\t Create (BV33) triangle mesh with %d triangles: \n", numTriangles);

}

// Setup common cooking params
void setupCommonCookingParams(PxCookingParams& params, bool skipMeshCleanup, bool skipEdgeData)
{
        // we suppress the triangle mesh remap table computation to gain some speed, as we will not need it
    // in this snippet
    params.suppressTriangleMeshRemapTable = true;

    // If DISABLE_CLEAN_MESH is set, the mesh is not cleaned during the cooking. The input mesh must be valid.
    // The following conditions are true for a valid triangle mesh :
    //  1. There are no duplicate vertices(within specified vertexWeldTolerance.See PxCookingParams::meshWeldTolerance)
    //  2. There are no large triangles(within specified PxTolerancesScale.)
    // It is recommended to run a separate validation check in debug/checked builds, see below.

    if (!skipMeshCleanup)
        params.meshPreprocessParams &= ~static_cast<PxMeshPreprocessingFlags>(PxMeshPreprocessingFlag::eDISABLE_CLEAN_MESH);
    else
        params.meshPreprocessParams |= PxMeshPreprocessingFlag::eDISABLE_CLEAN_MESH;

    // If DISABLE_ACTIVE_EDGES_PREDOCOMPUTE is set, the cooking does not compute the active (convex) edges, and instead
    // marks all edges as active. This makes cooking faster but can slow down contact generation. This flag may change
    // the collision behavior, as all edges of the triangle mesh will now be considered active.
    if (!skipEdgeData)
        params.meshPreprocessParams &= ~static_cast<PxMeshPreprocessingFlags>(PxMeshPreprocessingFlag::eDISABLE_ACTIVE_EDGES_PRECOMPUTE);
    else
        params.meshPreprocessParams |= PxMeshPreprocessingFlag::eDISABLE_ACTIVE_EDGES_PRECOMPUTE;
}

// Creates a triangle mesh using BVH34 midphase with different settings.
void createBV34TriangleMesh(const char* name, PxU32 numVertices, const PxVec3* vertices, PxU32 numTriangles, const PxU32* indices,
    bool skipMeshCleanup, bool skipEdgeData, const PxU32 numTrisPerLeaf)
{


    PxTriangleMeshDesc meshDesc;
    meshDesc.points.count = numVertices;
    meshDesc.points.data = vertices;
    meshDesc.points.stride = sizeof(PxVec3);
    meshDesc.triangles.count = numTriangles;
    meshDesc.triangles.data = indices;
    meshDesc.triangles.stride = 3 * sizeof(PxU32);

    std::lock_guard<std::mutex> lock(gCookingLock);
    PxCookingParams params = gCooking->getParams();

    // Create BVH34 midphase
    params.midphaseDesc = PxMeshMidPhase::eBVH34;

    // setup common cooking params
    setupCommonCookingParams(params, skipMeshCleanup, skipEdgeData);

    // Cooking mesh with less triangles per leaf produces larger meshes with better runtime performance
    // and worse cooking performance. Cooking time is better when more triangles per leaf are used.
#if PX_PHYSICS_VERSION_MAJOR==3
    params.midphaseDesc.mBVH34Desc.numTrisPerLeaf = numTrisPerLeaf;
#else
	params.midphaseDesc.mBVH34Desc.numPrimsPerLeaf = numTrisPerLeaf;
#endif



    gCooking->setParams(params);

    PxDefaultFileOutputStream outBuffer(name);
    gCooking->cookTriangleMesh(meshDesc, outBuffer);

    // Print the elapsed time for comparison
    printf("\t -----------------------------------------------\n");
    printf("\t Create triangle mesh with %d triangles: \n", numTriangles);
    !skipEdgeData ? printf("\t\t Precompute edge data on\n") : printf("\t\t Precompute edge data off\n");
    !skipMeshCleanup ? printf("\t\t Mesh cleanup on\n") : printf("\t\t Mesh cleanup off\n");
    printf("\t\t Num triangles per leaf: %d \n", numTrisPerLeaf);
}



void createTriangleMesh(const char* name, PxVec3 vertices[], int pointsCount, uint32_t indices[], int triCount)
{
    // Favor runtime speed, cleaning the mesh and precomputing active edges. Store the mesh in a stream.
    // These are the default settings, suitable for offline cooking.
    createBV33TriangleMesh(name, pointsCount, vertices, triCount, indices);
}

uint64_t loadTriangleMesh(const char* name)
{
	PxTriangleMesh* triMesh = nullptr;
	PxDefaultFileInputData stream(name);
	if (stream.isValid()) triMesh = gPhysics->createTriangleMesh(stream);

	if (!triMesh) logError(string("PhysXSharpNative loadTriangleMesh: cannot load '") + (name ? name : "") + "'");
	return gTriangleMeshes.add(triMesh);
}

EXPORT uint64_t createConvexMesh(APIVec3* vertices, int pointsCount)
{
	const auto verticesPx = reinterpret_cast<PxVec3*>(vertices);
	return createConvexMesh<PxConvexMeshCookingType::eQUICKHULL, true, 32>(pointsCount, verticesPx);

}
EXPORT void cleanupTriangleMesh(uint64_t ref)
{
	if (PxTriangleMesh* mesh = gTriangleMeshes.remove(ref)) mesh->release();
}

EXPORT void cleanupConvexMesh(uint64_t ref)
{
	if (PxConvexMesh* mesh = gConvexMeshes.remove(ref)) mesh->release();
}

EXPORT uint64_t createBoxGeometry(APIVec3 half)
{
	return gGeometries.add(new PxGeometryHolder(PxBoxGeometry(ToPxVec3(half))));
}
EXPORT void cleanupGeometry(uint64_t ref)
{
	delete gGeometries.remove(ref);
}

// geoType: 1 a shared simple geometry (createSphere/Box/CapsuleGeometry), 2 a convex mesh, 3 a triangle mesh.
static bool geometryOf(int geoType, uint64_t ref, PxGeometryHolder& out)
{
	if (geoType == 1)
	{
		const PxGeometryHolder* geometry = gGeometries.get(ref);
		if (!geometry) return false;
		out = *geometry;
		return true;
	}
	if (geoType == 2)
	{
		PxConvexMesh* mesh = gConvexMeshes.get(ref);
		if (!mesh) return false;
		out.storeAny(PxConvexMeshGeometry(mesh));
		return true;
	}
	if (geoType == 3)
	{
		PxTriangleMesh* mesh = gTriangleMeshes.get(ref);
		if (!mesh) return false;
		out.storeAny(PxTriangleMeshGeometry(mesh));
		return true;
	}
	return false;
}

static void setupGeometryType(int type, int refGeoCount, const uint64_t refGeo[], PxRigidActor& rigid, PxMaterial& mat)
{
	for (int i = 0; i < refGeoCount; i++)
	{
		PxGeometryHolder geometry;
		if (!geometryOf(type, refGeo[i], geometry))
		{
			unknownRef("createRigid", type == 1 ? "geometry" : type == 2 ? "convex mesh" : type == 3 ? "triangle mesh" : "geometry type", refGeo[i]);
			continue;
		}
		PxRigidActorExt::createExclusiveShape(rigid, geometry.any(), mat);
	}
}

/// RIGID STATIC
// create
EXPORT uint64_t createRigidStatic(int geoType, uint64_t refGeo, uint64_t refScene, uint64_t refMat, APIVec3 pos, APIQuat quat, bool isTrigger)
{
	const uint64_t ref = nextActorRef();
	SceneData* scene = gScenes.get(refScene);
	PxMaterial* material = gMaterials.get(refMat);
	if (!scene) { unknownRef("createRigidStatic", "scene", refScene); return ref; }
	if (!material) { unknownRef("createRigidStatic", "material", refMat); return ref; }

	const auto rigid = gPhysics->createRigidStatic(PxTransform(ToPxVec3(pos), ToPxQuat(quat)));
	rigid->userData = reinterpret_cast<void*>(ref);

	const uint64_t refGeoArr[] = { refGeo };
	setupGeometryType(geoType, 1, refGeoArr, *rigid, *material);

	if (isTrigger && rigid->getNbShapes() > 0)
	{
		PxShape* triggerShape;
		rigid->getShapes(&triggerShape, 1);
		triggerShape->setFlag(PxShapeFlag::eSIMULATION_SHAPE, true);
		triggerShape->setFlag(PxShapeFlag::eSCENE_QUERY_SHAPE, true);

		PxFilterData filterData;
		filterData.word0 = 1;

		triggerShape->setSimulationFilterData(filterData);
	}

	scene->scene->addActor(*rigid);
	{
		std::lock_guard<std::mutex> lock(gActorsLock);
		gStatics.emplace(ref, rigid);
	}
	return ref;
}
EXPORT void destroyRigidStatic(uint64_t ref)
{
	PxRigidStatic* actor = takeLocked(gStatics, ref);
	if (!actor) return unknownRef("destroyRigidStatic", "static", ref);
	if (PxScene* scene = actor->getScene()) scene->removeActor(*actor);
	actor->release();
}

EXPORT void destroyTerrain(uint64_t ref)
{
	PxRigidStatic* actor = takeLocked(gTerrains, ref);
	if (!actor) return unknownRef("destroyTerrain", "terrain", ref);
	if (PxScene* scene = actor->getScene()) scene->removeActor(*actor);
	actor->release();
}

EXPORT APIVec3 getTerrainPosition(uint64_t ref)
{
	PxRigidStatic* actor = findLocked(gTerrains, ref);
	if (!actor) return APIVec3();
	return ToVec3(actor->getGlobalPose().p);
}

EXPORT void setTerrainPosition(uint64_t ref, APIVec3 p)
{
	if (PxRigidStatic* actor = findLocked(gTerrains, ref)) actor->setGlobalPose(PxTransform(ToPxVec3(p)));
}


// get
EXPORT APIVec3 getRigidStaticPosition(uint64_t ref)
{
	PxRigidStatic* actor = findLocked(gStatics, ref);
	if (!actor) return APIVec3();
	return ToVec3(actor->getGlobalPose().p);
}
EXPORT APIQuat getRigidStaticRotation(uint64_t ref)
{
	PxRigidStatic* actor = findLocked(gStatics, ref);
	if (!actor) return APIQuat();
	return ToQuat(actor->getGlobalPose().q);
}

// set
EXPORT void setRigidDynamicLockFlag(uint64_t refScene, uint64_t ref, PxRigidDynamicLockFlag::Enum lockFlag, bool value)
{
	if (PxRigidDynamic* rigid = dynamicOf(refScene, ref)) rigid->setRigidDynamicLockFlag(lockFlag, value);
}



// set
EXPORT void setRigidStaticPosition(uint64_t ref, APIVec3 p)
{
	// Keeps the rotation (it used to reset it to identity).
	PxRigidStatic* actor = findLocked(gStatics, ref);
	if (!actor) return;
	PxTransform pose = actor->getGlobalPose();
	pose.p = ToPxVec3(p);
	actor->setGlobalPose(pose);
}
EXPORT void setRigidStaticRotation(uint64_t ref, APIQuat q)
{
	// Keeps the position (it used to reset it to the origin).
	PxRigidStatic* actor = findLocked(gStatics, ref);
	if (!actor) return;
	PxTransform pose = actor->getGlobalPose();
	pose.q = ToPxQuat(q);
	actor->setGlobalPose(pose);
}

/// RIGID DYNAMIC
// set
EXPORT void setRigidDynamicTransform(uint64_t refScene, uint64_t ref, APITransform t)
{
	if (PxRigidDynamic* rigid = dynamicOf(refScene, ref)) rigid->setGlobalPose(ToPxTrans(t));
}


// The managed binding passes no inflation (getBounds(scene, ref)): the old third parameter read a stray register.
EXPORT APIBounds3 getBounds(uint64_t refScene, uint64_t ref)
{
	PxRigidDynamic* rigid = dynamicOf(refScene, ref);
	if (!rigid) return APIBounds3();
	const auto bounds = rigid->getWorldBounds(1.01f);
	return ToBounds3(bounds);
}


EXPORT void setRigidDynamicKinematicTarget(uint64_t refScene, uint64_t ref, APITransform t)
{
	if (PxRigidDynamic* rigid = dynamicOf(refScene, ref)) rigid->setKinematicTarget(ToPxTrans(t));
}


EXPORT void setRigidDynamicLinearVelocity(uint64_t refScene, uint64_t ref, APIVec3 v)
{
	if (PxRigidDynamic* rigid = dynamicOf(refScene, ref)) rigid->setLinearVelocity(ToPxVec3(v), true);
}

EXPORT APIVec3 getRigidDynamicLinearVelocity(uint64_t refScene, uint64_t ref)
{
	PxRigidDynamic* rigid = dynamicOf(refScene, ref);
	if (!rigid) return APIVec3();
	return ToVec3(rigid->getLinearVelocity());
}

EXPORT void setRigidDynamicLinearDamping(uint64_t refScene, uint64_t ref, float v)
{
	if (PxRigidDynamic* rigid = dynamicOf(refScene, ref)) rigid->setLinearDamping(v);
}

EXPORT void setRigidDynamicAngularDamping(uint64_t refScene, uint64_t ref, float v)
{
	if (PxRigidDynamic* rigid = dynamicOf(refScene, ref)) rigid->setAngularDamping(v);
}

EXPORT void addRigidDynamicForce(uint64_t refScene, uint64_t ref, APIVec3 v, PxForceMode::Enum forceMode)
{
	if (PxRigidDynamic* rigid = dynamicOf(refScene, ref)) rigid->addForce(ToPxVec3(v), forceMode);
}

EXPORT void addRigidDynamicTorque(uint64_t refScene, uint64_t ref, APIVec3 v, PxForceMode::Enum forceMode)
{
	if (PxRigidDynamic* rigid = dynamicOf(refScene, ref)) rigid->addTorque(ToPxVec3(v), forceMode);
}
EXPORT void setRigidDynamicAngularVelocity(uint64_t refScene, uint64_t ref, APIVec3 v)
{
	if (PxRigidDynamic* rigid = dynamicOf(refScene, ref)) rigid->setAngularVelocity(ToPxVec3(v), true);
}


EXPORT void setRigidDynamicMaxLinearVelocity(uint64_t refScene, uint64_t ref, float v)
{
#if PX_PHYSICS_VERSION_MAJOR==4
	if (PxRigidDynamic* rigid = dynamicOf(refScene, ref)) rigid->setMaxLinearVelocity(v);
#else
	PX_UNUSED(refScene); PX_UNUSED(ref); PX_UNUSED(v);
#endif

}
EXPORT void setRigidDynamicMaxAngularVelocity(uint64_t refScene, uint64_t ref, float v)
{
	if (PxRigidDynamic* rigid = dynamicOf(refScene, ref)) rigid->setMaxAngularVelocity(v);
}
EXPORT void setRigidDynamicWord(uint64_t refScene, uint64_t ref, uint32_t word)
{
	PxRigidDynamic* rigid = dynamicOf(refScene, ref);
	if (!rigid) return;

	// Every shape of the body (it used to set the first one only).
	const PxU32 shapeCount = rigid->getNbShapes();
	for (PxU32 i = 0; i < shapeCount; i++)
	{
		PxShape* shape;
		rigid->getShapes(&shape, 1, i);
		auto filterData = shape->getSimulationFilterData();
		filterData.word1 = word;
		shape->setSimulationFilterData(filterData);
	}
	// A pair the old word killed would otherwise stay dead until the two bounds part and meet again.
	if (PxScene* scene = rigid->getScene()) scene->resetFiltering(*rigid);
}
EXPORT void setRigidDynamicDisable(uint64_t refScene, uint64_t ref, bool disabled)
{
	PxRigidDynamic* rigid = dynamicOf(refScene, ref);
	if (!rigid) return;
	const auto flags = rigid->getActorFlags();
	rigid->setActorFlags(disabled ? flags | PxActorFlag::eDISABLE_SIMULATION :
	                                flags & ~PxActorFlag::eDISABLE_SIMULATION);
}

// get
EXPORT APITransform getRigidDynamicTransform(uint64_t refScene, uint64_t ref)
{
	PxRigidDynamic* rigid = dynamicOf(refScene, ref);
	if (!rigid)
	{
		logError("PhysXSharpNative getRigidDynamicTransform: unknown body " + to_string(ref) + " in scene " + to_string(refScene));
		return APITransform();
	}
	return ToTrans(rigid->getGlobalPose());
}


EXPORT APIVec3 getRigidDynamicAngularVelocity(uint64_t refScene, uint64_t ref)
{
	PxRigidDynamic* rigid = dynamicOf(refScene, ref);
	if (!rigid) return APIVec3();
	return ToVec3(rigid->getAngularVelocity());
}

EXPORT float getRigidDynamicMaxAngularVelocity(uint64_t refScene, uint64_t ref)
{
	PxRigidDynamic* rigid = dynamicOf(refScene, ref);
	return rigid ? rigid->getMaxAngularVelocity() : 0;
}
EXPORT float getRigidDynamicMaxLinearVelocity(uint64_t refScene, uint64_t ref)
{
#if PX_PHYSICS_VERSION_MAJOR==4
	PxRigidDynamic* rigid = dynamicOf(refScene, ref);
	return rigid ? rigid->getMaxLinearVelocity() : 0;
#else
	PX_UNUSED(refScene); PX_UNUSED(ref);
	return 0;
#endif
}



// create
EXPORT uint64_t createRigidDynamic(int geoType, int refGeoCount, uint64_t refGeo[], uint64_t refScene, uint64_t refMat, bool kinematic, bool ccd, bool retain, bool disableGravity, bool isTrigger, float mass, unsigned int word, APIVec3 pos, APIQuat quat)
{
	PX_UNUSED(retain);
	const uint64_t ref = nextActorRef();
	SceneData* scene = gScenes.get(refScene);
	PxMaterial* material = gMaterials.get(refMat);
	if (!scene) { unknownRef("createRigidDynamic", "scene", refScene); return ref; }
	if (!material) { unknownRef("createRigidDynamic", "material", refMat); return ref; }

	const auto rigid = gPhysics->createRigidDynamic(PxTransform(ToPxVec3(pos), ToPxQuat(quat)));
	rigid->userData = reinterpret_cast<void*>(ref);

	rigid->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC, kinematic);
	if(!kinematic)
		rigid->setRigidBodyFlag(PxRigidBodyFlag::eENABLE_CCD, ccd);

	if(disableGravity)
		rigid->setActorFlags(PxActorFlag::Enum::eDISABLE_GRAVITY);

	rigid->setMass(mass);

	setupGeometryType(geoType, refGeoCount, refGeo, *rigid, *material);

	PxFilterData filterData;
	// word1 - collision group: equal words never collide (filterShader)
	filterData.word1 = word;
	// word0 - trigger word
	if(isTrigger) filterData.word0 = 1;

	const PxU32 shapeCount = rigid->getNbShapes();
	for (PxU32 i = 0; i < shapeCount; ++i)
	{
		PxShape* shape;
		rigid->getShapes(&shape, 1, i);
		shape->setSimulationFilterData(filterData);
	}

	scene->scene->addActor(*rigid);
	scene->dynamics.emplace(ref, rigid);

	return ref;
}


EXPORT void destroyRigidDynamic(uint64_t refScene, uint64_t ref)
{
	SceneData* scene = gScenes.get(refScene);
	if (!scene) return unknownRef("destroyRigidDynamic", "scene", refScene);
	const auto it = scene->dynamics.find(ref);
	if (it == scene->dynamics.end()) return unknownRef("destroyRigidDynamic", "body", ref);

	PxRigidDynamic* actor = it->second;
	scene->dynamics.erase(it);
	if (PxScene* owner = actor->getScene()) owner->removeActor(*actor);
	actor->release();
}

/// CAPSULE CHARACTER
EXPORT uint64_t createCapsuleCharacter(uint64_t refScene, uint64_t refMat, APIVec3 pos, APIVec3 up, float height, float radius, float stepOffset)
{
	const uint64_t ref = nextActorRef();
	SceneData* scene = gScenes.get(refScene);
	PxMaterial* material = gMaterials.get(refMat);
	if (!scene) { unknownRef("createCapsuleCharacter", "scene", refScene); return ref; }
	if (!material) { unknownRef("createCapsuleCharacter", "material", refMat); return ref; }

	PxCapsuleControllerDesc desc;
	desc.height = height;
	desc.radius = radius;
	desc.climbingMode = PxCapsuleClimbingMode::eCONSTRAINED;
	desc.contactOffset = 0.08;
	desc.scaleCoeff = 1.0;
	desc.volumeGrowth = 1.01f;
	desc.position = ToPxVec3d(pos);
	desc.upDirection = ToPxVec3(up);
	desc.stepOffset = stepOffset;
	desc.material = material;

	const auto c = scene->controllers->createController(desc);
	if (!c)
	{
		logError("PhysXSharpNative createCapsuleCharacter: invalid controller description");
		return ref;
	}
	auto data = new ControllerData{ c, PxVec3(0, 0, 0), PxControllerCollisionFlag::eCOLLISION_SIDES };
	c->setUserData(data);
	c->getActor()->userData = reinterpret_cast<void*>(ref);

	std::lock_guard<std::mutex> lock(gActorsLock);
	gControllers.emplace(ref, data);
	return ref;
}
EXPORT void destroyController(uint64_t ref)
{
	ControllerData* data = takeLocked(gControllers, ref);
	if (!data) return unknownRef("destroyController", "character", ref);
	data->controller->release();
	delete data;
}

// get
EXPORT APIDoubleVec3 getControllerPosition(uint64_t ref)
{
	ControllerData* data = findLocked(gControllers, ref);
	if (!data) return APIDoubleVec3();
	return ToVec3d(data->controller->getPosition());
}
EXPORT APIDoubleVec3 getControllerFootPosition(uint64_t ref)
{
	ControllerData* data = findLocked(gControllers, ref);
	if (!data) return APIDoubleVec3();
	return ToVec3d(data->controller->getFootPosition());
}

// set
EXPORT void setControllerPosition(uint64_t ref, APIDoubleVec3 p)
{
	if (ControllerData* data = findLocked(gControllers, ref)) data->controller->setPosition(ToPxVec3d(p));
}

EXPORT void setControllerFootPosition(uint64_t ref, APIDoubleVec3 p)
{
	if (ControllerData* data = findLocked(gControllers, ref)) data->controller->setFootPosition(ToPxVec3d(p));
}


// word0 == 1: a "trigger" body; word1: collision group, equal groups never collide (a hull and its own turrets).
static PxFilterFlags filterShader(
	PxFilterObjectAttributes attributes0,
	PxFilterData filterData0,
	PxFilterObjectAttributes attributes1,
	PxFilterData filterData1,
	PxPairFlags& pairFlags,
	const void* constantBlock,
	PxU32 constantBlockSize)
{
    PX_UNUSED(constantBlockSize);
    PX_UNUSED(constantBlock);

    if(filterData0.word1 == filterData1.word1)
    {
       return PxFilterFlag::eKILL;
    }

    pairFlags = PxPairFlag::eDETECT_DISCRETE_CONTACT
                | PxPairFlag::eDETECT_CCD_CONTACT
                | PxPairFlag::eNOTIFY_TOUCH_FOUND
                | PxPairFlag::eNOTIFY_TOUCH_PERSISTS;

    // A trigger pair is never solved, and its report needs no contact points (ContactReport::onContact).
    if((filterData0.word0 == 1) || (filterData1.word0 == 1))
    {
        return PxFilterFlag::eDEFAULT;
    }

    pairFlags |= PxPairFlag::eNOTIFY_CONTACT_POINTS;

    if (!(PxFilterObjectIsKinematic(attributes0) && PxFilterObjectIsKinematic(attributes1)))
    {
        pairFlags |= PxPairFlag::eSOLVE_CONTACT;
    }

    return PxFilterFlag::eDEFAULT;
}

PxHeightFieldDesc createHeighfieldDesc(const PxI16* heightmap, const uint64_t nbCols, const uint64_t nbRows,
                                       const PxReal thickness = -1, const PxReal convexEdgeThreshold = 0,
                                       const bool noBoundaries = false)
{
	PX_UNUSED(thickness);
	const PxU32 hfNumVerts = nbCols * nbRows;

	const auto samples = static_cast<PxHeightFieldSample*>(platformAlignedAlloc(
		sizeof(PxHeightFieldSample) * hfNumVerts));
	memset(samples, 0, hfNumVerts * sizeof(PxHeightFieldSample));

	for (PxU32 x = 0; x < nbRows; x++)
	{
		for (PxU32 y = 0; y < nbCols; y++)
		{
			samples[x + y * nbRows].height = heightmap[y + x * nbRows];
		}
	}

	PxHeightFieldDesc hfDesc;

	hfDesc.format = PxHeightFieldFormat::eS16_TM;
	hfDesc.nbColumns = nbCols;
	hfDesc.nbRows = nbRows;
	// hfDesc.thickness = thickness;
	hfDesc.convexEdgeThreshold = convexEdgeThreshold;

	if (noBoundaries)
		hfDesc.flags = PxHeightFieldFlag::eNO_BOUNDARY_EDGES;

	hfDesc.samples.data = samples;
	hfDesc.samples.stride = sizeof(PxHeightFieldSample);
	return hfDesc;
}


EXPORT uint64_t createTerrain(PxI16* heightmap, uint64_t hfSize,
							  PxReal thickness, PxReal convexEdgeThreshold, bool noBoundaries,
							  PxReal heightScale, PxReal rowScale, PxReal columnScale,
							  uint64_t refScene, uint64_t refMat, APIVec3 pos)
{
	const uint64_t ref = nextActorRef();
	SceneData* scene = gScenes.get(refScene);
	PxMaterial* material = gMaterials.get(refMat);
	if (!scene) { unknownRef("createTerrain", "scene", refScene); return ref; }
	if (!material) { unknownRef("createTerrain", "material", refMat); return ref; }

	const auto hfDesc = createHeighfieldDesc(heightmap, hfSize, hfSize, thickness, convexEdgeThreshold, noBoundaries);

	PxHeightField* aHeightField;
	{
		std::lock_guard<std::mutex> lock(gCookingLock);
		aHeightField = gCooking->createHeightField(hfDesc, gPhysics->getPhysicsInsertionCallback());
	}
	platformAlignedFree(const_cast<void*>(hfDesc.samples.data));
	if (!aHeightField)
	{
		logError("PhysXSharpNative createTerrain: cooking failed");
		return ref;
	}

	const PxHeightFieldGeometry hfGeom(aHeightField, PxMeshGeometryFlags(), heightScale, rowScale, columnScale);
	const auto rigid = gPhysics->createRigidStatic(PxTransform(ToPxVec3(pos), PxQuat(PxIdentity)));
	rigid->userData = reinterpret_cast<void*>(ref);

	PxRigidActorExt::createExclusiveShape(*rigid, hfGeom, *material);
	scene->scene->addActor(*rigid);

	std::lock_guard<std::mutex> lock(gActorsLock);
	gTerrains.emplace(ref, rigid);
	return ref;
}


static bool terrainGeometry(const char* where, uint64_t ref, PxHeightFieldGeometry& geometry)
{
	PxRigidStatic* terrain = findLocked(gTerrains, ref);
	if (!terrain) { unknownRef(where, "terrain", ref); return false; }

	PxShape* shape;
	terrain->getShapes(&shape, 1);
	if (shape->getGeometryType() != PxGeometryType::eHEIGHTFIELD) {

		logError("shape geometry is not heightfield");
		return false;
	}
	geometry = shape->getGeometry().heightField();
	return true;
}

EXPORT PxReal sampleTerrainHeight(uint64_t ref, APIVec3 position)
{
	PxHeightFieldGeometry geo;
	if (!terrainGeometry("sampleTerrainHeight", ref, geo)) return 0;

	return geo.heightField->getHeight(position.x, position.z);
}




EXPORT PxU16 sampleTerrainHeightRowCol(uint64_t ref, PxU32 row, PxU32 col)
{
	PxHeightFieldGeometry geo;
	if (!terrainGeometry("sampleTerrainHeightRowCol", ref, geo)) return 0;

	return geo.heightField->getSample(row, col).height;
}

EXPORT PxReal sampleTerrainHeightNorm(uint64_t ref, APIVec3 normPos)
{
	PxHeightFieldGeometry geo;
	if (!terrainGeometry("sampleTerrainHeightNorm", ref, geo)) return 0;

	return geo.heightField->getSample(static_cast<PxU32>(normPos.x * geo.heightField->getNbRows()),
	                                  static_cast<PxU32>(normPos.z * geo.heightField->getNbColumns())).height;
}


EXPORT void modifyTerrain(uint64_t ref, PxI16* heightmap, uint64_t startCol, uint64_t startRow, uint64_t countCols, uint64_t countRows, PxReal heightScale, bool shrinkBounds)
{
	PX_UNUSED(heightScale);
	PxHeightFieldGeometry geo;
	if (!terrainGeometry("modifyTerrain", ref, geo)) return;

	// The sub-field is countCols x countRows (the scale used to land in the column count).
	auto subfieldDesc = createHeighfieldDesc(heightmap, countCols, countRows);

	// subfieldDesc.thickness = geo.heightField->getThickness();
	subfieldDesc.format = geo.heightField->getFormat();
	subfieldDesc.flags = geo.heightField->getFlags();

	geo.heightField->modifySamples(startCol, startRow, subfieldDesc, shrinkBounds);
	platformAlignedFree(const_cast<void*>(subfieldDesc.samples.data));
}

/// SCENE
EXPORT uint64_t createScene(APIVec3 gravity, ContactReportCallbackFunc func, TriggerReportCallbackFunc triggerFunc, bool enableCCD, bool enableEnhancedDetermenism)
{
	auto data = new SceneData(func, triggerFunc);

	PxSceneDesc sceneDesc(gPhysics->getTolerancesScale());
	sceneDesc.gravity = ToPxVec3(gravity);
	if (enableEnhancedDetermenism)
		sceneDesc.flags |= PxSceneFlag::eENABLE_ENHANCED_DETERMINISM;
	if (enableCCD)
		sceneDesc.flags |= PxSceneFlag::eENABLE_CCD;

	sceneDesc.cpuDispatcher	= gDispatcher;
	sceneDesc.filterShader = filterShader;
	sceneDesc.simulationEventCallback = &data->report;

	data->scene = gPhysics->createScene(sceneDesc);
	data->controllers = PxCreateControllerManager(*data->scene, false);

	const uint64_t ref = gScenes.add(data);
	data->scene->userData = reinterpret_cast<void*>(ref);

	PxPvdSceneClient* pvdClient = data->scene->getScenePvdClient();
	if(pvdClient)
	{
		pvdClient->setScenePvdFlag(PxPvdSceneFlag::eTRANSMIT_CONSTRAINTS, true);
		pvdClient->setScenePvdFlag(PxPvdSceneFlag::eTRANSMIT_CONTACTS, true);
		pvdClient->setScenePvdFlag(PxPvdSceneFlag::eTRANSMIT_SCENEQUERIES, true);
	}

	return ref;
}

EXPORT void stepPhysics(uint64_t ref, float dt)
{
	SceneData* scene = gScenes.get(ref);
	if (!scene) return unknownRef("stepPhysics", "scene", ref);

	scene->scene->simulate(dt);
	scene->scene->fetchResults(true);
}

EXPORT APIVec4 computePenetration(uint64_t refGeo1, int geoType1, uint64_t refGeo2, int geoType2, APITransform t1, APITransform t2)
{
	// Direction to move geometry 1 out of geometry 2, and the depth; zeros when they do not overlap.
	// Geometry 1 is a convex mesh (the only kind it took before) or a simple shape; geometry 2 may be a triangle mesh.
	const APIVec4 none = { 0, 0, 0, 0 };
	if (geoType1 != 1 && geoType1 != 2) return none;

	PxGeometryHolder geom1, geom2;
	if (!geometryOf(geoType1, refGeo1, geom1) || !geometryOf(geoType2, refGeo2, geom2)) return none;

	const PxTransform tr1 = ToPxTrans(t1);
	const PxTransform tr2 = ToPxTrans(t2);
	PxVec3 direction(0.0f);
	PxF32 depth = 0.0f;

	bool isPenetrating;
	if (geom2.getType() == PxGeometryType::eTRIANGLEMESH)
		isPenetrating = PxComputeTriangleMeshPenetration(direction, depth, geom1.any(), tr1, geom2.triangleMesh(), tr2, 4);
	else
		isPenetrating = PxGeometryQuery::computePenetration(direction, depth, geom1.any(), tr1, geom2.any(), tr2);

	if (!isPenetrating) return none;
	return { direction.x, direction.y, direction.z, depth };
}

EXPORT void cleanupScene(uint64_t ref)
{
	SceneData* data = gScenes.remove(ref);
	if (!data) return unknownRef("cleanupScene", "scene", ref);

	// Characters and bodies still in it go with it.
	{
		std::lock_guard<std::mutex> lock(gActorsLock);
		for (auto it = gControllers.begin(); it != gControllers.end();)
		{
			if (it->second->controller->getScene() == data->scene) { delete it->second; it = gControllers.erase(it); }
			else ++it;
		}
	}
	data->controllers->release();
	data->scene->release();
	for (auto& body : data->dynamics) body.second->release();
	delete data;
}
EXPORT uint64_t getSceneTimestamp(uint64_t ref)
{
	SceneData* scene = gScenes.get(ref);
	return scene ? scene->scene->getTimestamp() : 0;
}

void initLog(DebugLogFunc func, DebugLogErrorFunc func2)
{
	debugLog = func;
	debugLogError = func2;
}

void initPhysics(bool isCreatePvd, int numThreads, float toleranceLength, float toleranceSpeed, ErrorCallbackFunc func)
{
	debugLog("init physics native library " PHYSXSHARP_NATIVE_VERSION);
	debugLog(std::to_string(PX_PHYSICS_VERSION_MAJOR).c_str());
	debugLog(std::to_string(PX_PHYSICS_VERSION_MINOR).c_str());
	debugLog(std::to_string(PX_PHYSICS_VERSION_BUGFIX).c_str());


	gErrorCallback = std::make_shared<ErrorCallback>(func);

#if PX_PHYSICS_VERSION_MAJOR==3
	gFoundation = PxCreateFoundation(0x01000000, gAllocator, *gErrorCallback);
#else
	gFoundation = PxCreateFoundation(PX_PHYSICS_VERSION, gAllocator, *gErrorCallback);
#endif

	PxTolerancesScale scale;
	scale.length = toleranceLength;        // typical length of an object
	scale.speed = toleranceSpeed;        // typical speed of an object, gravity*1s is a reasonable choice

#if PX_PHYSICS_VERSION_MAJOR==3
	gCooking = PxCreateCooking(0x01000000, *gFoundation, PxCookingParams(scale));
#else
	gCooking = PxCreateCooking(PX_PHYSICS_VERSION, *gFoundation, PxCookingParams(scale));
#endif

	if(isCreatePvd)
	{
		gPvd = PxCreatePvd(*gFoundation);
		PxPvdTransport* transport = PxDefaultPvdSocketTransportCreate("127.0.0.1", 5425, 300);
        gPvd->connect(*transport,PxPvdInstrumentationFlag::eALL);
	}

#if PX_PHYSICS_VERSION_MAJOR==3
	gPhysics = PxCreatePhysics(0x03040300, *gFoundation, scale,true,gPvd);
#else
	gPhysics = PxCreatePhysics(PX_PHYSICS_VERSION, *gFoundation, scale,true,gPvd);
#endif

#if PX_PHYSICS_VERSION_MAJOR==3
	PxRegisterUnifiedHeightFields(*gPhysics);
#else
	PxRegisterHeightFields(*gPhysics);
#endif

	// Every scene steps on the thread that calls stepPhysics (the server steps each map on its own thread).
	// A shared pool of numThreads workers made each simulate() hand its tasks over and fetchResults() wait for them,
	// behind the tasks of every other map. PHYSXSHARP_WORKER_THREADS=N brings a shared pool of N workers back.
	PxU32 workers = 0;
	if (const char* env = getenv("PHYSXSHARP_WORKER_THREADS"))
		workers = static_cast<PxU32>(atoi(env) > 0 ? atoi(env) : 0);
	gDispatcher = PxDefaultCpuDispatcherCreate(workers);
	debugLog(workers == 0
		? ("scenes step on the calling thread (asked for " + std::to_string(numThreads) + " workers)").c_str()
		: ("scenes step on a shared pool of " + std::to_string(workers) + " workers").c_str());
}

EXPORT uint64_t createMaterial(float staticFriction, float dynamicFriction, float restitution)
{
	return gMaterials.add(gPhysics->createMaterial(staticFriction, dynamicFriction, restitution));
}

EXPORT void cleanupMaterial(uint64_t ref)
{
	if (PxMaterial* material = gMaterials.remove(ref)) material->release();
}



EXPORT void cleanupPhysics()
{
	PX_RELEASE(gPhysics);
	if(gPvd)
	{
		PxPvdTransport* transport = gPvd->getTransport();

		gPvd->release();
		gPvd = nullptr;

		PX_RELEASE(transport)
	}
	PX_RELEASE(gFoundation);
}
