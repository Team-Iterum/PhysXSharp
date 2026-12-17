// PhysXSharpNative.h : Include file for standard system include files,
// or project specific include files.

#pragma once


#define NDEBUG

#include <memory>
#include <string>
#include <sstream>
#include <vector>
#include <utility>
#include "PxPhysicsAPI.h"

#if defined(_MSC_VER)
    #define PX_DEBUG 1
    #define PX_CHECKED 1
#endif

#if defined(_MSC_VER)
    //  Microsoft
    #define EXPORT extern "C" __declspec(dllexport)
#else
	#define EXPORT extern "C" __attribute__((visibility("default")))
#endif


struct APIVec3
{
    float x;
    float y;
    float z;
};

struct APIVec4
{
    float x;
    float y;
    float z;
    float w;
};


struct APIDoubleVec3
{
    double x;
    double y;
    double z;
};

struct APIQuat
{
    float x;
    float y;
    float z;
    float w;
};

struct APITransform
{
    APIQuat q;
    APIVec3 p;
};

struct APIBounds3 
{
    APIVec3 minimum;
    APIVec3 maximum;
};

typedef void (*OverlapCallback)(uint64_t* refs);
typedef void (*RaycastCallback)(int index, uint64_t t1, physx::PxF32 distance, APIVec3 position, APIVec3 normal);
typedef void (*ErrorCallbackFunc)(const char* message);
typedef void (*DebugLogFunc)(const char* message);
typedef void (*DebugLogErrorFunc)(const char* message);
typedef void (*ContactReportCallbackFunc)(int index, int count, const uint64_t ref0, const uint64_t ref1, APIVec3 normal, APIVec3 position, APIVec3 impulse, float separation, int faceIndex0, int faceIndex1);
typedef void (*TriggerReportCallbackFunc)(const uint64_t ref0, const uint64_t ref1);

#define ToPxVec3(v) physx::PxVec3(v.x, v.y, v.z)
#define ToPxVec3d(v) physx::PxExtendedVec3(v.x, v.y, v.z)
#define ToPxQuat(q) physx::PxQuat(q.x, q.y, q.z, q.w)
#define ToPxTrans(t) PxTransform(ToPxVec3(t.p), ToPxQuat(t.q))
#define ToVec3(v) { v.x, v.y, v.z }
#define ToVec3d(v) { v.x, v.y, v.z }
#define ToQuat(q) { q.x, q.y, q.z, q.w }
#define ToTrans(t) { ToQuat(t.q), ToVec3(t.p) }
#define ToBounds3(b) { ToVec3(b.minimum), ToVec3(b.maximum) }

#define PX_RELEASE(x) if(x) { x->release(); x = nullptr; }
static DebugLogFunc debugLog = nullptr;
static DebugLogErrorFunc debugLogError = nullptr;

#if defined(_MSC_VER)
    void AssertError(const char* exp, const char* file, int line, bool& ignoreError)
    {
        std::stringstream oss;
        oss << "Assert: " << exp;
        oss << " " << file << ":" << std::to_string(line);

        debugLogError(oss.str().c_str());
    }

    #define PXS_ASSERT(exp)                                                                                  \
    {                                                                                                        \
        static bool _ignore = false;                                                                         \
        ((void)((!!(exp)) || (!_ignore && (AssertError(#exp, __FILE__, __LINE__, _ignore), false))));        \
        __analysis_assume(!!(exp))                                                                           \
    }

#else
    #define PXS_ASSERT(exp) {}
#endif

// buffers typedefs
typedef physx::PxHitBuffer<physx::PxOverlapHit> PxHitOverlapBuffer;
typedef physx::PxHitBuffer<physx::PxRaycastHit> PxHitRaycastBuffer;

template <int maxN>
struct OverlapBufferN : public PxHitOverlapBuffer
{
    physx::PxOverlapHit hits[maxN];
    OverlapBufferN(physx::PxU32 max) : PxHitBuffer<physx::PxOverlapHit>(hits, max) {}
};

template <int maxN>
struct RaycastBufferN : public PxHitRaycastBuffer
{
    physx::PxRaycastHit hits[maxN];
    RaycastBufferN(physx::PxU32 max) : PxHitBuffer<physx::PxRaycastHit>(hits, max) {}
};


class ErrorCallback final : public physx::PxErrorCallback
{
private:
	ErrorCallbackFunc callback;
public:
	explicit ErrorCallback(ErrorCallbackFunc func)
	{
		callback = func;
	}

	void reportError(physx::PxErrorCode::Enum code, const char* message, const char* file, int line) override
	{
		callback(message);
	}
};

struct FilterGroup
{
    enum Enum
    {
        eOBJECT        = (1 << 0),
        eTRIGGER       = (1 << 1),
    };
};

// Contact reports of one scene, called from fetchResults on the thread that steps it.
// A "trigger" here is a simulation shape with filter word0 = 1 (createRigidDynamic/createRigidStatic): its pairs are
// never solved and report touches without contact points (filterShader); one triggerCallback per touching actor pair
// and step. Other pairs report each contact point (up to ContactBufferSize per shape pair; the server drops reports
// with index >= 32) through callback(index, count, ...).
class ContactReport final : public physx::PxSimulationEventCallback
{
private:
    static const physx::PxU32 ContactBufferSize = 32;
    ContactReportCallbackFunc callback;
    TriggerReportCallbackFunc triggerCallback;
    physx::PxContactPairPoint contacts[ContactBufferSize];
public:
    explicit ContactReport(ContactReportCallbackFunc func, TriggerReportCallbackFunc triggerFunc)
    {
        callback = func;
        triggerCallback = triggerFunc;
    }

    static bool isTriggerShape(const physx::PxShape* shape) { return shape->getSimulationFilterData().word0 == 1; }

    void onContact(const physx::PxContactPairHeader &pairHeader,
                   const physx::PxContactPair *pairs,
                   physx::PxU32 nbPairs) override
    {
        using namespace physx;

        // A removed actor leaves a dangling pointer in the header: nothing to report about it.
        if (pairHeader.flags & (PxContactPairHeaderFlag::eREMOVED_ACTOR_0 | PxContactPairHeaderFlag::eREMOVED_ACTOR_1))
            return;
        if (pairHeader.actors[0] == pairHeader.actors[1]) return;

        const uint64_t ref0 = reinterpret_cast<uint64_t>(pairHeader.actors[0]->userData);
        const uint64_t ref1 = reinterpret_cast<uint64_t>(pairHeader.actors[1]->userData);

        for (PxU32 i = 0; i < nbPairs; i++)
        {
            const PxContactPair& pair = pairs[i];
            if (pair.flags & (PxContactPairFlag::eREMOVED_SHAPE_0 | PxContactPairFlag::eREMOVED_SHAPE_1)) continue;
            if (isTriggerShape(pair.shapes[0]) || isTriggerShape(pair.shapes[1]))
            {
                triggerCallback(ref0, ref1);
                return;
            }
        }

        for (PxU32 i = 0; i < nbPairs; i++)
        {
            const PxContactPair& pair = pairs[i];
            if (pair.contactCount == 0) continue;
            if (pair.flags & (PxContactPairFlag::eREMOVED_SHAPE_0 | PxContactPairFlag::eREMOVED_SHAPE_1)) continue;

            const PxU32 count = pair.extractContacts(contacts, ContactBufferSize);
            for (PxU32 j = 0; j < count; j++)
            {
                const PxContactPairPoint& c = contacts[j];
                callback(static_cast<int>(j), static_cast<int>(count), ref0, ref1, ToVec3(c.normal), ToVec3(c.position),
                         ToVec3(c.impulse), c.separation, static_cast<int>(c.internalFaceIndex0), static_cast<int>(c.internalFaceIndex1));
            }
        }
    }

    void onConstraintBreak(physx::PxConstraintInfo* constraints, physx::PxU32 count)	override { PX_UNUSED(constraints); PX_UNUSED(count); }
    void onWake(physx::PxActor** actors, physx::PxU32 count)							override { PX_UNUSED(actors); PX_UNUSED(count); }
    void onSleep(physx::PxActor** actors, physx::PxU32 count)							override { PX_UNUSED(actors); PX_UNUSED(count); }
    
    void onTrigger(physx::PxTriggerPair* pairs, physx::PxU32 count)                     override { PX_UNUSED(pairs); PX_UNUSED(count); }
    void onAdvance(const physx::PxRigidBody*const*, const physx::PxTransform*, const physx::PxU32) override {}
};


void createBV33TriangleMesh(const char* name, physx::PxU32 numVertices, const physx::PxVec3* vertices, physx::PxU32 numTriangles, const physx::PxU32* indices);
EXPORT void createTriangleMesh(const char* name, physx::PxVec3 vertices[], int pointsCount, uint32_t indices[], int triCount);

EXPORT void initLog(DebugLogFunc func, DebugLogErrorFunc func2);

EXPORT void initPhysics(bool isCreatePvd, int numThreads, float toleranceLength, float toleranceSpeed, ErrorCallbackFunc func);

EXPORT uint64_t loadTriangleMesh(const char* name);