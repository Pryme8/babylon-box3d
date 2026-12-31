// Box3D -> JavaScript shim for the Babylon.js Box3DPlugin.
//
// Design goals:
//  * Flat C ABI, no embind. Every entry point takes and returns plain ints/floats so calls from
//    JavaScript are cheap. Structs are returned through a shared scratch buffer (bx_Scratch()).
//  * Integer "slots" instead of box3d's 64-bit ids. JavaScript never sees a b3BodyId.
//  * Babylon shapes are created independently of bodies, box3d shapes live on a body. A
//    "shape desc" (bxShapeDesc) stores the geometry and is instantiated on a body when attached.
//  * Events are copied into flat typed buffers once per step so the plugin can read them with a
//    single HEAPF32 view.

#include "box3d/box3d.h"
#include "box3d/collision.h"
#include "box3d/math_functions.h"

#include <emscripten/emscripten.h>
#include <float.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define BX_EXPORT EMSCRIPTEN_KEEPALIVE

// ---------------------------------------------------------------------------------------------
// Shared buffers
// ---------------------------------------------------------------------------------------------

#define BX_SCRATCH_SIZE 64
static float s_scratch[BX_SCRATCH_SIZE];

BX_EXPORT float* bx_Scratch( void )
{
	return s_scratch;
}

BX_EXPORT void* bx_Alloc( int bytes )
{
	return malloc( (size_t)( bytes > 0 ? bytes : 1 ) );
}

BX_EXPORT void bx_Free( void* p )
{
	free( p );
}

BX_EXPORT int bx_GetVersion( void )
{
	b3Version v = b3GetVersion();
	return v.major * 10000 + v.minor * 100 + v.revision;
}

// World positions cross the boundary in doubles. Entry points take them as doubles, and those that give one back
// write it to s_scratchF64 (or a double buffer beside their float records) as well as to the float scratch. A build with
// BOX3D_DOUBLE_PRECISION keeps them exact far from the origin; the default build holds floats, so there the doubles
// are its floats widened, and the floats are what they always were.
#define BX_SCRATCH_F64_SIZE 16
static double s_scratchF64[BX_SCRATCH_F64_SIZE];

BX_EXPORT double* bx_ScratchF64( void )
{
	return s_scratchF64;
}

/// 1 when this module was built with BOX3D_DOUBLE_PRECISION, so world positions are held in doubles.
BX_EXPORT int bx_IsDoublePrecision( void )
{
	return b3IsDoublePrecision() ? 1 : 0;
}

typedef struct bxDoubleBuffer
{
	double* data;
	int count;
	int capacity;
} bxDoubleBuffer;

static void bxDoubleBuffer_Reserve( bxDoubleBuffer* buf, int count )
{
	if ( count <= buf->capacity )
	{
		return;
	}
	int capacity = buf->capacity == 0 ? 256 : buf->capacity;
	while ( capacity < count )
	{
		capacity *= 2;
	}
	buf->data = (double*)realloc( buf->data, (size_t)capacity * sizeof( double ) );
	buf->capacity = capacity;
}

/// A world position from three doubles: exact in a double precision build, rounded to float in the default one, as a
/// float argument always was.
static b3Pos bxPos( double x, double y, double z )
{
	b3Pos p = { x, y, z };
	return p;
}

typedef struct bxFloatBuffer
{
	float* data;
	int count;
	int capacity;
} bxFloatBuffer;

static void bxFloatBuffer_Reserve( bxFloatBuffer* buf, int count )
{
	if ( count <= buf->capacity )
	{
		return;
	}
	int capacity = buf->capacity == 0 ? 256 : buf->capacity;
	while ( capacity < count )
	{
		capacity *= 2;
	}
	buf->data = (float*)realloc( buf->data, (size_t)capacity * sizeof( float ) );
	buf->capacity = capacity;
}

// ---------------------------------------------------------------------------------------------
// Slot tables
// ---------------------------------------------------------------------------------------------

#define BX_MAX_WORLDS 8
static b3WorldId s_worlds[BX_MAX_WORLDS];
// the worlds whose steps leave Box3D's clock off (bx_World_EnableTimer); zero, the default, is on
static int s_timerOff[BX_MAX_WORLDS];

// Height fields have no local transform in box3d, so an offset height field is placed on a static
// helper body that shares the Babylon body's slot.
typedef struct bxHelper
{
	b3BodyId id;
	b3Transform local;
} bxHelper;

typedef struct bxBody
{
	b3BodyId id;
	int world;
	int alive;
	// begin/end touch events and hit events on this body's shapes (Babylon's COLLISION_STARTED/FINISHED and CONTINUED)
	int contactEvents;
	int hitEvents;
	int shapeDesc;
	b3ShapeId* shapes;
	// the description each shape came from, and the description owning its geometry: the same, except for a mesh in a
	// container, where a transformed copy of the mesh is baked for this body (see bxInstantiate)
	int* shapeDescs;
	int* geomDescs;
	int shapeCount;
	int shapeCapacity;
	bxHelper* helpers;
	int helperCount;
	int helperCapacity;
	// The body's feature key: each of its shapes gets (featureKey << BX_FEATURE_INDEX_BITS) | its index in the body as
	// Box3D's b3ShapeDef::featureKey, which orders new contacts, continuous collision and cast ties. 0 until it is set.
	uint64_t featureKey;
	// A clip plane (wasm/patches/0006): contact points on its positive side, where n.p + d > 0 like Babylon's clip
	// planes, or within twice the linear slop of it, are dropped from this body's contacts with shapes whose category
	// bits meet clipMask. Off while clipEnabled is 0.
	int clipEnabled;
	double clipPlane[4];
	uint64_t clipMask;
	// Motion locks (bx_Body_SetMotionLocks): bits 0 to 2 the world's linear axes, 3 to 5 its angular ones. All three angular
	// ones are Box3D's fixed rotation; the rest are held by a motion lock joint to a static body of their own, whose z is
	// the free world axis lockFree when two angular axes are locked.
	int locks;
	int lockFree;
	b3BodyId lockAnchor;
	b3JointId lockJoint;
} bxBody;

#define BX_FEATURE_INDEX_BITS 20

static void bxReleaseBodyShapes( bxBody* body, int destroyShapes );

static bxBody* s_bodies;
static int s_bodyCount;
static int s_bodyCapacity;
static int* s_freeBodies;
static int s_freeBodyCount;

typedef enum bxShapeKind
{
	bx_sphereDesc = 0,
	bx_capsuleDesc = 1,
	bx_hullDesc = 2,
	bx_meshDesc = 3,
	bx_heightFieldDesc = 4,
	bx_containerDesc = 5,
} bxShapeKind;

typedef struct bxChild
{
	int desc;
	b3Transform transform;
	b3Vec3 scale;
} bxChild;

typedef struct bxShapeDesc
{
	int kind;
	int alive;
	// Number of live box3d shapes that reference mesh/height-field memory owned by this desc.
	int refCount;
	b3Sphere sphere;
	b3Capsule capsule;
	b3HullData* hull;
	b3MeshData* mesh;
	b3Vec3 meshScale;
	b3HeightFieldData* heightField;
	b3Vec3 offset;
	float friction;
	float restitution;
	float density;
	uint64_t categoryBits;
	uint64_t maskBits;
	int groupIndex;
	float rollingResistance;
	int isSensor;
	// Box3D's b3ShapeDef::invokeContactCreation, on by default: a static shape made with it is marked as moved in the
	// broad phase's static tree and is paired on the next step. Off, it waits to be found by a moving shape. A container
	// that has it off turns it off for every shape made from its children.
	int invokeContactCreation;
	bxChild* children;
	int childCount;
	int childCapacity;
} bxShapeDesc;

static bxShapeDesc* s_descs;
static int s_descCount;
static int s_descCapacity;
static int* s_freeDescs;
static int s_freeDescCount;

typedef struct bxJoint
{
	b3JointId id;
	int alive;
} bxJoint;

static bxJoint* s_joints;
static int s_jointCount;
static int s_jointCapacity;
static int* s_freeJoints;
static int s_freeJointCount;

static int bxAllocSlot( void** table, int elementSize, int* count, int* capacity, int** freeList, int* freeCount )
{
	if ( *freeCount > 0 )
	{
		*freeCount -= 1;
		return ( *freeList )[*freeCount];
	}
	if ( *count == 0 )
	{
		// slot 0 is reserved as the null slot
		*count = 1;
	}
	if ( *count >= *capacity )
	{
		int newCapacity = *capacity == 0 ? 64 : *capacity * 2;
		*table = realloc( *table, (size_t)newCapacity * (size_t)elementSize );
		*freeList = (int*)realloc( *freeList, (size_t)newCapacity * sizeof( int ) );
		*capacity = newCapacity;
	}
	int slot = *count;
	*count += 1;
	memset( (char*)*table + (size_t)slot * (size_t)elementSize, 0, (size_t)elementSize );
	return slot;
}

static int bxAllocBody( void )
{
	return bxAllocSlot( (void**)&s_bodies, sizeof( bxBody ), &s_bodyCount, &s_bodyCapacity, &s_freeBodies, &s_freeBodyCount );
}

static int bxAllocDesc( void )
{
	return bxAllocSlot( (void**)&s_descs, sizeof( bxShapeDesc ), &s_descCount, &s_descCapacity, &s_freeDescs, &s_freeDescCount );
}

static int bxAllocJoint( void )
{
	return bxAllocSlot( (void**)&s_joints, sizeof( bxJoint ), &s_jointCount, &s_jointCapacity, &s_freeJoints, &s_freeJointCount );
}

/// Slot lookups that failed on a non zero slot. Every entry point returns quietly when it does not recognize a slot,
/// which is the right thing during teardown but hides the two ways this can go wrong for real: a body used after it
/// was destroyed, and a box3d.js loader paired with a box3d.wasm from a different build, where the exports line up
/// with the wrong functions. The plugin reads this and says so once.
static int s_rejectedSlots;

/// Rejected slot lookups since the module was created. Slot 0 means "none" and is not counted.
BX_EXPORT int bx_GetRejectedSlotCount( void )
{
	return s_rejectedSlots;
}

static bxBody* bxGetBody( int slot )
{
	if ( slot <= 0 || slot >= s_bodyCount || s_bodies[slot].alive == 0 )
	{
		s_rejectedSlots += slot > 0 ? 1 : 0;
		return NULL;
	}
	return s_bodies + slot;
}

static bxShapeDesc* bxGetDesc( int slot )
{
	if ( slot <= 0 || slot >= s_descCount || s_descs[slot].alive == 0 )
	{
		s_rejectedSlots += slot > 0 ? 1 : 0;
		return NULL;
	}
	return s_descs + slot;
}

static b3JointId bxGetJointId( int slot )
{
	if ( slot <= 0 || slot >= s_jointCount || s_joints[slot].alive == 0 )
	{
		return b3_nullJointId;
	}
	b3JointId id = s_joints[slot].id;
	if ( b3Joint_IsValid( id ) == false )
	{
		return b3_nullJointId;
	}
	return id;
}

static b3WorldId bxGetWorld( int slot )
{
	if ( slot <= 0 || slot > BX_MAX_WORLDS )
	{
		s_rejectedSlots += slot > 0 ? 1 : 0;
		return b3_nullWorldId;
	}
	b3WorldId world = s_worlds[slot - 1];
	s_rejectedSlots += B3_IS_NULL( world ) ? 1 : 0;
	return world;
}

static int bxBodySlotFromId( b3BodyId bodyId )
{
	if ( b3Body_IsValid( bodyId ) == false )
	{
		return 0;
	}
	return (int)(intptr_t)b3Body_GetUserData( bodyId );
}

static int bxBodySlotFromShape( b3ShapeId shapeId )
{
	if ( b3Shape_IsValid( shapeId ) == false )
	{
		return 0;
	}
	return bxBodySlotFromId( b3Shape_GetBody( shapeId ) );
}

static int bxDescSlotFromShape( b3ShapeId shapeId )
{
	if ( b3Shape_IsValid( shapeId ) == false )
	{
		return 0;
	}
	return (int)(intptr_t)b3Shape_GetUserData( shapeId );
}

// ---------------------------------------------------------------------------------------------
// Math helpers
// ---------------------------------------------------------------------------------------------

static b3Vec3 bxVec3( float x, float y, float z )
{
	b3Vec3 v = { x, y, z };
	return v;
}

static b3Quat bxQuat( float x, float y, float z, float w )
{
	b3Quat q = { { x, y, z }, w };
	return b3NormalizeQuat( q );
}

static b3Transform bxTransform( float px, float py, float pz, float qx, float qy, float qz, float qw )
{
	b3Transform xf = { { px, py, pz }, { { qx, qy, qz }, qw } };
	xf.q = b3NormalizeQuat( xf.q );
	return xf;
}

static void bxWriteVec3( int offset, b3Vec3 v )
{
	s_scratch[offset + 0] = v.x;
	s_scratch[offset + 1] = v.y;
	s_scratch[offset + 2] = v.z;
}

static void bxWriteQuat( int offset, b3Quat q )
{
	s_scratch[offset + 0] = q.v.x;
	s_scratch[offset + 1] = q.v.y;
	s_scratch[offset + 2] = q.v.z;
	s_scratch[offset + 3] = q.s;
}

static b3Vec3 bxMulScale( b3Vec3 a, b3Vec3 b )
{
	return bxVec3( a.x * b.x, a.y * b.y, a.z * b.z );
}

static float bxMaxAbsScale( b3Vec3 s )
{
	float m = fabsf( s.x );
	if ( fabsf( s.y ) > m )
	{
		m = fabsf( s.y );
	}
	if ( fabsf( s.z ) > m )
	{
		m = fabsf( s.z );
	}
	return m;
}

static int bxIsIdentity( b3Transform xf, b3Vec3 scale )
{
	return xf.p.x == 0.0f && xf.p.y == 0.0f && xf.p.z == 0.0f && xf.q.v.x == 0.0f && xf.q.v.y == 0.0f && xf.q.v.z == 0.0f &&
		   xf.q.s == 1.0f && scale.x == 1.0f && scale.y == 1.0f && scale.z == 1.0f;
}

// ---------------------------------------------------------------------------------------------
// Worker threads
// ---------------------------------------------------------------------------------------------
//
// The threaded build spreads a world step over several threads. Box3D can do that on its own, but its scheduler
// creates threads with the world and joins them when the world is destroyed, and joining is what breaks in a browser:
// a worker emscripten has not finished starting cannot get going while the main thread sits in pthread_join waiting
// for it, and the page stops there for good. Disposing a scene and building the next one in the same function is
// enough to reach that, so it is not a corner.
//
// The shim brings its own task system instead, which box3d takes through the world definition. The threads are
// created once, shared by every world and never joined, so worlds come and go without touching them. The design is
// the one box3d uses internally - a task ring, a semaphore, and a caller that runs pending tasks itself while it
// waits - and box3d still splits the work by worker count, so results do not change.

#ifdef __EMSCRIPTEN_PTHREADS__

#include <pthread.h>
#include <sched.h>
#include <semaphore.h>
#include <stdatomic.h>

// Emscripten pre-spawns BX_WORKER_POOL workers when the module loads (wasm/build.mjs passes the same number to
// PTHREAD_POOL_SIZE). Staying inside that is what keeps pthread_create from having to start a worker on the spot.
#ifndef BX_WORKER_POOL
#define BX_WORKER_POOL 8
#endif
#define BX_MAX_WORKERS ( BX_WORKER_POOL + 1 < B3_MAX_WORKERS ? BX_WORKER_POOL + 1 : B3_MAX_WORKERS )

// Tasks live for one step and the ring is rewound at the top of every step, so this only has to cover a single step.
// Box3D's own scheduler holds 256 with 32 workers.
#define BX_TASK_CAPACITY 512

enum bxTaskStatus
{
	bxTaskFree = 0,
	bxTaskPending = 1,
	bxTaskClaimed = 2,
	bxTaskComplete = 3,
};

typedef struct bxTask
{
	b3TaskCallback* callback;
	void* context;
	atomic_int status;
} bxTask;

static bxTask s_tasks[BX_TASK_CAPACITY];
static atomic_int s_taskCount;
static sem_t s_taskSemaphore;
static int s_workerThreads;
static int s_poolStarted;

// Claims and runs one pending task. Returns 1 if it ran something.
static int bxRunOneTask( void )
{
	int count = atomic_load( &s_taskCount );
	if ( count > BX_TASK_CAPACITY )
	{
		count = BX_TASK_CAPACITY;
	}
	for ( int i = 0; i < count; ++i )
	{
		bxTask* task = s_tasks + i;
		if ( atomic_load( &task->status ) != bxTaskPending )
		{
			continue;
		}
		int expected = bxTaskPending;
		if ( atomic_compare_exchange_strong( &task->status, &expected, bxTaskClaimed ) == 0 )
		{
			continue;
		}
		task->callback( task->context );
		atomic_store( &task->status, bxTaskComplete );
		return 1;
	}
	return 0;
}

static void* bxWorkerMain( void* context )
{
	( (void)( context ) );
	for ( ;; )
	{
		// only worker threads block here; the thread that calls the step never does
		sem_wait( &s_taskSemaphore );
		while ( bxRunOneTask() )
		{
		}
	}
	return NULL;
}

// Grows the shared pool. Called while creating a world, never during a step.
static int bxEnsureWorkers( int threads )
{
	if ( threads > BX_WORKER_POOL )
	{
		threads = BX_WORKER_POOL;
	}
	if ( s_poolStarted == 0 )
	{
		if ( sem_init( &s_taskSemaphore, 0, 0 ) != 0 )
		{
			return 0;
		}
		s_poolStarted = 1;
	}
	while ( s_workerThreads < threads )
	{
		pthread_t thread;
		if ( pthread_create( &thread, NULL, bxWorkerMain, NULL ) != 0 )
		{
			break;
		}
		// nothing ever joins these: they live as long as the module does
		pthread_detach( thread );
		s_workerThreads++;
	}
	// what this world may use, not how big the shared pool has grown for some other world
	return s_workerThreads < threads ? s_workerThreads : threads;
}

static void* bxEnqueueTask( b3TaskCallback* task, void* taskContext, void* userContext, b3TaskType type )
{
	( (void)( userContext ) );
	( (void)( type ) );
	int slot = atomic_fetch_add( &s_taskCount, 1 );
	if ( slot >= BX_TASK_CAPACITY )
	{
		// more tasks in one step than the ring holds: run it here and tell box3d there is nothing to wait for
		task( taskContext );
		return NULL;
	}
	bxTask* entry = s_tasks + slot;
	entry->callback = task;
	entry->context = taskContext;
	// publishes the callback and context with it
	atomic_store( &entry->status, bxTaskPending );
	sem_post( &s_taskSemaphore );
	return entry;
}

static void bxFinishTask( void* userTask, void* userContext )
{
	( (void)( userContext ) );
	if ( userTask == NULL )
	{
		return;
	}
	bxTask* entry = userTask;
	while ( atomic_load( &entry->status ) != bxTaskComplete )
	{
		// carry a share of the step rather than spinning on it, which is also what keeps this from blocking
		if ( bxRunOneTask() == 0 )
		{
			sched_yield();
		}
	}
}

// Rewinds the ring for a step. Every task from the last step has completed, because finishTask waited for each one.
static void bxResetTasks( void )
{
	atomic_store( &s_taskCount, 0 );
}

#else

#define BX_MAX_WORKERS 1

#endif

// ---------------------------------------------------------------------------------------------
// World
// ---------------------------------------------------------------------------------------------

// ---------------------------------------------------------------------------------------------
// Clip planes (wasm/patches/0006)
// ---------------------------------------------------------------------------------------------

// Called from Box3D's workers during a step: only reads.
static const bxBody* bxClipBody( b3ShapeId shapeId, b3ShapeId otherId )
{
	int slot = (int)(intptr_t)b3Body_GetUserData( b3Shape_GetBody( shapeId ) );
	const bxBody* body = s_bodies + slot;
	if ( slot <= 0 || slot >= s_bodyCount || body->clipEnabled == 0 )
	{
		return NULL;
	}
	return ( b3Shape_GetFilter( otherId ).categoryBits & body->clipMask ) != 0 ? body : NULL;
}

static int bxIsClipped( const bxBody* body, b3Pos point )
{
	if ( body == NULL )
	{
		return 0;
	}
	// A surface lying in the plane, such as the wall a portal is on, is clipped too: points within twice the linear
	// slop in front of the plane count as past it, which covers a resting contact's point between the surfaces and the
	// 5 mm skin mesh and height field contacts carry.
	const double* n = body->clipPlane;
	return n[0] * point.x + n[1] * point.y + n[2] * point.z + n[3] > -2.0 * B3_LINEAR_SLOP;
}

// Drops the points either body's clip plane clips; Box3D drops the manifolds left empty.
static int bxClipManifolds( b3ShapeId shapeIdA, b3ShapeId shapeIdB, b3Pos originA, b3Manifold* manifolds, int manifoldCount,
							void* context )
{
	(void)context;
	const bxBody* a = bxClipBody( shapeIdA, shapeIdB );
	const bxBody* b = bxClipBody( shapeIdB, shapeIdA );
	if ( a == NULL && b == NULL )
	{
		return manifoldCount;
	}
	for ( int i = 0; i < manifoldCount; ++i )
	{
		b3Manifold* manifold = manifolds + i;
		int kept = 0;
		for ( int j = 0; j < manifold->pointCount; ++j )
		{
			// A speculative point is made while the surfaces are still apart, by up to the distance the body covers in
			// the step against a mesh, and it lies midway between them (convex shapes) or on shape B (meshes and height
			// fields). Either way it can sit in front of the plane while the surface it would push on lies in it, and a
			// body falling into a portal would stop dead on the surface the portal is on. So each body also tests the
			// point moved one separation toward the other shape, along the normal, which points from A to B: on or past
			// that shape's surface.
			const b3ManifoldPoint* mp = manifold->points + j;
			b3Pos point = b3OffsetPos( originA, mp->anchorA );
			b3Vec3 gap = b3MulSV( mp->separation, manifold->normal );
			int clipped = bxIsClipped( a, point ) || bxIsClipped( a, b3OffsetPos( point, gap ) ) || bxIsClipped( b, point ) ||
						  bxIsClipped( b, b3OffsetPos( point, b3Neg( gap ) ) );
			if ( clipped == 0 )
			{
				manifold->points[kept] = manifold->points[j];
				kept += 1;
			}
		}
		manifold->pointCount = kept;
	}
	return manifoldCount;
}

// Continuous collision has only its time of impact point.
static bool bxClipPreSolve( b3ShapeId shapeIdA, b3ShapeId shapeIdB, b3Pos point, b3Vec3 normal, void* context )
{
	(void)normal;
	(void)context;
	return bxIsClipped( bxClipBody( shapeIdA, shapeIdB ), point ) == 0 && bxIsClipped( bxClipBody( shapeIdB, shapeIdA ), point ) == 0;
}

/// Clips the body's contacts with a plane, see bxBody::clipPlane; enabled 0 removes it. The plane is normalized, so
/// its normal need not be unit length. Wakes the body so its contacts are made again.
BX_EXPORT void bx_Body_SetClipPlane( int slot, int enabled, double nx, double ny, double nz, double d, unsigned int mask )
{
	bxBody* body = bxGetBody( slot );
	if ( body == NULL || b3Body_IsValid( body->id ) == false )
	{
		return;
	}
	double length = sqrt( nx * nx + ny * ny + nz * nz );
	body->clipEnabled = enabled != 0 && length > 0.0;
	length = length > 0.0 ? length : 1.0;
	body->clipPlane[0] = nx / length;
	body->clipPlane[1] = ny / length;
	body->clipPlane[2] = nz / length;
	body->clipPlane[3] = d / length;
	body->clipMask = (uint64_t)mask;
	for ( int i = 0; i < body->shapeCount; ++i )
	{
		if ( b3Shape_IsValid( body->shapes[i] ) )
		{
			b3Shape_EnablePreSolveEvents( body->shapes[i], body->clipEnabled != 0 );
		}
	}
	if ( b3Body_GetType( body->id ) != b3_staticBody )
	{
		b3Body_SetAwake( body->id, true );
	}
}

/// scratchF64: [enabled, nx, ny, nz, d, mask]
BX_EXPORT void bx_Body_GetClipPlane( int slot )
{
	memset( s_scratchF64, 0, 6 * sizeof( double ) );
	bxBody* body = bxGetBody( slot );
	if ( body == NULL || b3Body_IsValid( body->id ) == false )
	{
		return;
	}
	s_scratchF64[0] = body->clipEnabled;
	for ( int i = 0; i < 4; ++i )
	{
		s_scratchF64[1 + i] = body->clipPlane[i];
	}
	s_scratchF64[5] = (double)( body->clipMask & 0xffffffffu );
}

BX_EXPORT int bx_GetMaxWorkers( void )
{
	return BX_MAX_WORKERS;
}

BX_EXPORT int bx_CreateWorld( float gx, float gy, float gz, int workerCount )
{
	if ( workerCount < 1 )
	{
		workerCount = 1;
	}
	if ( workerCount > BX_MAX_WORKERS )
	{
		workerCount = BX_MAX_WORKERS;
	}
	for ( int i = 0; i < BX_MAX_WORLDS; ++i )
	{
		if ( B3_IS_NULL( s_worlds[i] ) )
		{
			b3WorldDef def = b3DefaultWorldDef();
			def.gravity = bxVec3( gx, gy, gz );
			def.workerCount = 1;
#ifdef __EMSCRIPTEN_PTHREADS__
			if ( workerCount > 1 )
			{
				// the shared pool, not box3d's own threads, and however many of them actually started
				def.workerCount = (uint32_t)( bxEnsureWorkers( workerCount - 1 ) + 1 );
				if ( def.workerCount > 1 )
				{
					def.enqueueTask = bxEnqueueTask;
					def.finishTask = bxFinishTask;
					def.userTaskContext = NULL;
				}
			}
#endif
			s_worlds[i] = b3CreateWorld( &def );
			// both only run for shapes with pre-solve events, which only clip planes turn on
			b3World_SetManifoldCallback( s_worlds[i], bxClipManifolds, NULL );
			b3World_SetPreSolveCallback( s_worlds[i], bxClipPreSolve, NULL );
			s_timerOff[i] = 0;
			return i + 1;
		}
	}
	return 0;
}

BX_EXPORT int bx_World_GetWorkerCount( int w )
{
	b3WorldId worldId = bxGetWorld( w );
	return B3_IS_NULL( worldId ) ? 0 : b3World_GetWorkerCount( worldId );
}

BX_EXPORT void bx_DestroyWorld( int w )
{
	b3WorldId worldId = bxGetWorld( w );
	if ( B3_IS_NULL( worldId ) )
	{
		return;
	}
	b3DestroyWorld( worldId );
	s_worlds[w - 1] = b3_nullWorldId;
	for ( int i = 1; i < s_bodyCount; ++i )
	{
		if ( s_bodies[i].alive && s_bodies[i].world == w )
		{
			// the world is gone, so the shapes are too, but their geometry still has to be released: mesh and height
			// field descriptions are reference counted and a mesh baked for this body is owned by it
			bxReleaseBodyShapes( s_bodies + i, 0 );
			free( s_bodies[i].shapes );
			free( s_bodies[i].shapeDescs );
			free( s_bodies[i].geomDescs );
			free( s_bodies[i].helpers );
			memset( s_bodies + i, 0, sizeof( bxBody ) );
			s_freeBodies[s_freeBodyCount++] = i;
		}
	}
}

BX_EXPORT void bx_World_Step( int w, float dt, int subSteps )
{
	b3WorldId worldId = bxGetWorld( w );
	if ( B3_IS_NULL( worldId ) )
	{
		return;
	}
#ifdef __EMSCRIPTEN_PTHREADS__
	bxResetTasks();
#endif
	// Box3D's clock is one switch for every world, so each world's step sets it for itself and puts it back after
	b3EnableTimer( s_timerOff[w - 1] == 0 );
	b3World_Step( worldId, dt, subSteps );
	b3EnableTimer( true );
}

/// Turns Box3D's clock on or off for this world's steps (b3EnableTimer, wasm/patches/0007). It is on by default. A step
/// reads the clock dozens of times, only to time itself for the profile and the stall logs, and in JavaScript each read
/// is a call out of the module that allocates. Off, a step reads no clock and the timings bx_World_GetStats reports are
/// zero; the world steps the same, bit for bit, either way.
BX_EXPORT void bx_World_EnableTimer( int w, int flag )
{
	if ( B3_IS_NON_NULL( bxGetWorld( w ) ) )
	{
		s_timerOff[w - 1] = flag == 0;
	}
}

BX_EXPORT int bx_World_IsTimerEnabled( int w )
{
	return B3_IS_NON_NULL( bxGetWorld( w ) ) && s_timerOff[w - 1] == 0;
}

BX_EXPORT void bx_World_SetGravity( int w, float gx, float gy, float gz )
{
	b3WorldId worldId = bxGetWorld( w );
	if ( B3_IS_NULL( worldId ) )
	{
		return;
	}
	b3World_SetGravity( worldId, bxVec3( gx, gy, gz ) );
}

BX_EXPORT void bx_World_SetMaximumLinearSpeed( int w, float speed )
{
	b3WorldId worldId = bxGetWorld( w );
	if ( B3_IS_NON_NULL( worldId ) )
	{
		b3World_SetMaximumLinearSpeed( worldId, speed );
	}
}

BX_EXPORT float bx_World_GetMaximumLinearSpeed( int w )
{
	b3WorldId worldId = bxGetWorld( w );
	return B3_IS_NON_NULL( worldId ) ? b3World_GetMaximumLinearSpeed( worldId ) : 0.0f;
}

BX_EXPORT void bx_World_EnableSleeping( int w, int flag )
{
	b3WorldId worldId = bxGetWorld( w );
	if ( B3_IS_NON_NULL( worldId ) )
	{
		b3World_EnableSleeping( worldId, flag != 0 );
	}
}

BX_EXPORT void bx_World_EnableContinuous( int w, int flag )
{
	b3WorldId worldId = bxGetWorld( w );
	if ( B3_IS_NON_NULL( worldId ) )
	{
		b3World_EnableContinuous( worldId, flag != 0 );
	}
}

BX_EXPORT void bx_World_SetContactTuning( int w, float hertz, float dampingRatio, float contactSpeed )
{
	b3WorldId worldId = bxGetWorld( w );
	if ( B3_IS_NON_NULL( worldId ) )
	{
		b3World_SetContactTuning( worldId, hertz, dampingRatio, contactSpeed );
	}
}

/// How many restitution passes a step makes after the solver, [0, 63]. Box3D's default is 2; more can leave a bouncing
/// box spinning less.
BX_EXPORT void bx_World_SetRestitutionIterations( int w, int iterations )
{
	b3WorldId worldId = bxGetWorld( w );
	if ( B3_IS_NON_NULL( worldId ) )
	{
		b3World_SetRestitutionIterations( worldId, iterations < 0 ? 0 : iterations );
	}
}

BX_EXPORT int bx_World_GetRestitutionIterations( int w )
{
	b3WorldId worldId = bxGetWorld( w );
	return B3_IS_NON_NULL( worldId ) ? b3World_GetRestitutionIterations( worldId ) : 0;
}

/// Restitution propagation: the restitution passes also solve the contacts without restitution, so a bounce carries
/// on through the bodies it reaches instead of stopping at the first.
BX_EXPORT void bx_World_EnableRestitutionPropagation( int w, int flag )
{
	b3WorldId worldId = bxGetWorld( w );
	if ( B3_IS_NON_NULL( worldId ) )
	{
		b3World_EnableRestitutionPropagation( worldId, flag != 0 );
	}
}

BX_EXPORT int bx_World_IsRestitutionPropagationEnabled( int w )
{
	b3WorldId worldId = bxGetWorld( w );
	return B3_IS_NON_NULL( worldId ) && b3World_IsRestitutionPropagationEnabled( worldId ) ? 1 : 0;
}

/// How far from isotropic a body's inertia may be, [0, 1], before Box3D integrates its gyroscopic torque. Only bodies
/// made or given mass after the call see a new value.
BX_EXPORT void bx_World_SetIsotropicInertiaTolerance( int w, float tolerance )
{
	b3WorldId worldId = bxGetWorld( w );
	if ( B3_IS_NON_NULL( worldId ) )
	{
		b3World_SetIsotropicInertiaTolerance( worldId, b3ClampFloat( tolerance, 0.0f, 1.0f ) );
	}
}

BX_EXPORT float bx_World_GetIsotropicInertiaTolerance( int w )
{
	b3WorldId worldId = bxGetWorld( w );
	return B3_IS_NON_NULL( worldId ) ? b3World_GetIsotropicInertiaTolerance( worldId ) : 0.0f;
}

BX_EXPORT void bx_World_Explode( int w, double px, double py, double pz, float radius, float falloff, float impulsePerArea )
{
	b3WorldId worldId = bxGetWorld( w );
	if ( B3_IS_NULL( worldId ) )
	{
		return;
	}
	b3ExplosionDef def = b3DefaultExplosionDef();
	def.position = bxPos( px, py, pz );
	def.radius = radius;
	def.falloff = falloff;
	def.impulsePerArea = impulsePerArea;
	b3World_Explode( worldId, &def );
}

BX_EXPORT int bx_World_GetAwakeBodyCount( int w )
{
	b3WorldId worldId = bxGetWorld( w );
	return B3_IS_NON_NULL( worldId ) ? b3World_GetAwakeBodyCount( worldId ) : 0;
}

/// Number of joint force/torque threshold events from the last step. The plugin does not consume them; with the
/// default thresholds (FLT_MAX) this stays 0.
BX_EXPORT int bx_World_GetJointEventCount( int w )
{
	b3WorldId worldId = bxGetWorld( w );
	return B3_IS_NON_NULL( worldId ) ? b3World_GetJointEvents( worldId ).count : 0;
}

/// The most the world's step stack has held at once, in bytes. Box3D grows the stack to 1.5 times this and keeps it.
BX_EXPORT int bx_World_GetStackUsed( int w )
{
	b3WorldId worldId = bxGetWorld( w );
	return B3_IS_NON_NULL( worldId ) ? b3World_GetCounters( worldId ).stackUsed : 0;
}

/// scratch: [bodyCount, shapeCount, contactCount, jointCount, islandCount, stepMs, collideMs, solveMs]
BX_EXPORT void bx_World_GetStats( int w )
{
	b3WorldId worldId = bxGetWorld( w );
	memset( s_scratch, 0, 8 * sizeof( float ) );
	if ( B3_IS_NULL( worldId ) )
	{
		return;
	}
	b3Counters counters = b3World_GetCounters( worldId );
	b3Profile profile = b3World_GetProfile( worldId );
	s_scratch[0] = (float)counters.bodyCount;
	s_scratch[1] = (float)counters.shapeCount;
	s_scratch[2] = (float)counters.contactCount;
	s_scratch[3] = (float)counters.jointCount;
	s_scratch[4] = (float)counters.islandCount;
	s_scratch[5] = profile.step;
	s_scratch[6] = profile.collide;
	s_scratch[7] = profile.solve;
}

// ---------------------------------------------------------------------------------------------
// Events
// ---------------------------------------------------------------------------------------------

static int bxShapeIndex( const bxBody* body, b3ShapeId shapeId );

static bxFloatBuffer s_moveEvents;
static bxFloatBuffer s_contactEvents;
static bxFloatBuffer s_sensorEvents;
// Each hit event's velocities, beside its record
static bxFloatBuffer s_hitVelocities;

#define BX_MOVE_EVENT_STRIDE 9
#define BX_CONTACT_EVENT_STRIDE 14
#define BX_SENSOR_EVENT_STRIDE 5
#define BX_HIT_VELOCITY_STRIDE 12

BX_EXPORT float* bx_MoveEventsPtr( void )
{
	return s_moveEvents.data;
}

BX_EXPORT float* bx_ContactEventsPtr( void )
{
	return s_contactEvents.data;
}

/// For each hit event of the last bx_World_GetContactEvents, in the order of their records: the velocities the two bodies
/// began the step with, before the hit changed them: [vax, vay, vaz, wax, way, waz, vbx, vby, vbz, wbx, wby, wbz], v the
/// velocity of the center of mass and w the angular velocity. Zero for a static body.
BX_EXPORT float* bx_HitVelocitiesPtr( void )
{
	return s_hitVelocities.data;
}

BX_EXPORT float* bx_SensorEventsPtr( void )
{
	return s_sensorEvents.data;
}

/// Each record: [bodySlot, px, py, pz, qx, qy, qz, qw, fellAsleep]
BX_EXPORT int bx_World_GetMoveEvents( int w )
{
	b3WorldId worldId = bxGetWorld( w );
	s_moveEvents.count = 0;
	if ( B3_IS_NULL( worldId ) )
	{
		return 0;
	}
	b3BodyEvents events = b3World_GetBodyEvents( worldId );
	bxFloatBuffer_Reserve( &s_moveEvents, events.moveCount * BX_MOVE_EVENT_STRIDE );
	float* out = s_moveEvents.data;
	int count = 0;
	for ( int i = 0; i < events.moveCount; ++i )
	{
		const b3BodyMoveEvent* e = events.moveEvents + i;
		int slot = (int)(intptr_t)e->userData;
		if ( slot <= 0 )
		{
			continue;
		}
		out[0] = (float)slot;
		out[1] = e->transform.p.x;
		out[2] = e->transform.p.y;
		out[3] = e->transform.p.z;
		out[4] = e->transform.q.v.x;
		out[5] = e->transform.q.v.y;
		out[6] = e->transform.q.v.z;
		out[7] = e->transform.q.s;
		out[8] = e->fellAsleep ? 1.0f : 0.0f;
		out += BX_MOVE_EVENT_STRIDE;
		count += 1;
	}
	s_moveEvents.count = count;
	return count;
}

/// Writes the contact point, normal (from shape A to shape B) and the total normal impulse of a begin touch event,
/// taken from the contact's first manifold. Havok reports these on collision started events too.
static void bxWriteBeginTouchData( float* out, b3ContactId contactId, b3ShapeId shapeIdA )
{
	memset( out, 0, 7 * sizeof( float ) );
	if ( b3Contact_IsValid( contactId ) == false )
	{
		return;
	}
	b3ContactData data = b3Contact_GetData( contactId );
	if ( data.manifoldCount <= 0 || data.manifolds[0].pointCount <= 0 )
	{
		return;
	}
	const b3Manifold* manifold = data.manifolds + 0;
	// manifold anchors are relative to the center of mass of the contact's body A, which may be the event's shape B
	int flipped = B3_ID_EQUALS( data.shapeIdA, shapeIdA ) == false;
	b3Pos center = b3Body_GetWorldCenter( b3Shape_GetBody( data.shapeIdA ) );
	b3Vec3 anchor = b3Vec3_zero;
	float impulse = 0.0f;
	for ( int i = 0; i < manifold->pointCount; ++i )
	{
		anchor = b3Add( anchor, manifold->points[i].anchorA );
		impulse += manifold->points[i].totalNormalImpulse;
	}
	anchor = b3MulSV( 1.0f / (float)manifold->pointCount, anchor );
	b3Pos point = b3OffsetPos( center, anchor );
	b3Vec3 normal = flipped ? b3Neg( manifold->normal ) : manifold->normal;
	out[0] = point.x;
	out[1] = point.y;
	out[2] = point.z;
	out[3] = normal.x;
	out[4] = normal.y;
	out[5] = normal.z;
	out[6] = impulse;
}

/// Each record: [kind (0 begin, 1 end, 2 hit), shapeDescA, shapeDescB, bodyA, bodyB, px, py, pz, nx, ny, nz, value,
/// shapeIndexA, shapeIndexB]. Begin events carry the contact point, normal and the total normal impulse of the step, hit
/// events the point, normal and approach speed, end events nothing. The shape indices are each shape's place among its
/// body's shapes, which it keeps for the body's lifetime (-1 if not found).
BX_EXPORT int bx_World_GetContactEvents( int w )
{
	b3WorldId worldId = bxGetWorld( w );
	s_contactEvents.count = 0;
	if ( B3_IS_NULL( worldId ) )
	{
		return 0;
	}
	b3ContactEvents events = b3World_GetContactEvents( worldId );
	int total = events.beginCount + events.endCount + events.hitCount;
	bxFloatBuffer_Reserve( &s_contactEvents, total * BX_CONTACT_EVENT_STRIDE );
	bxFloatBuffer_Reserve( &s_hitVelocities, events.hitCount * BX_HIT_VELOCITY_STRIDE );
	float* out = s_contactEvents.data;
	float* velocities = s_hitVelocities.data;
	int count = 0;

	for ( int i = 0; i < events.beginCount; ++i )
	{
		const b3ContactBeginTouchEvent* e = events.beginEvents + i;
		int bodyA = bxBodySlotFromShape( e->shapeIdA );
		int bodyB = bxBodySlotFromShape( e->shapeIdB );
		if ( bodyA == 0 || bodyB == 0 )
		{
			continue;
		}
		out[0] = 0.0f;
		out[1] = (float)bxDescSlotFromShape( e->shapeIdA );
		out[2] = (float)bxDescSlotFromShape( e->shapeIdB );
		out[3] = (float)bodyA;
		out[4] = (float)bodyB;
		out[12] = (float)bxShapeIndex( s_bodies + bodyA, e->shapeIdA );
		out[13] = (float)bxShapeIndex( s_bodies + bodyB, e->shapeIdB );
		bxWriteBeginTouchData( out + 5, e->contactId, e->shapeIdA );
		out += BX_CONTACT_EVENT_STRIDE;
		count += 1;
	}

	for ( int i = 0; i < events.hitCount; ++i )
	{
		const b3ContactHitEvent* e = events.hitEvents + i;
		int bodyA = bxBodySlotFromShape( e->shapeIdA );
		int bodyB = bxBodySlotFromShape( e->shapeIdB );
		if ( bodyA == 0 || bodyB == 0 )
		{
			continue;
		}
		out[0] = 2.0f;
		out[1] = (float)bxDescSlotFromShape( e->shapeIdA );
		out[2] = (float)bxDescSlotFromShape( e->shapeIdB );
		out[3] = (float)bodyA;
		out[4] = (float)bodyB;
		out[12] = (float)bxShapeIndex( s_bodies + bodyA, e->shapeIdA );
		out[13] = (float)bxShapeIndex( s_bodies + bodyB, e->shapeIdB );
		out[5] = e->point.x;
		out[6] = e->point.y;
		out[7] = e->point.z;
		out[8] = e->normal.x;
		out[9] = e->normal.y;
		out[10] = e->normal.z;
		out[11] = e->approachSpeed;
		const b3Vec3 hitVelocities[4] = { e->linearVelocityA, e->angularVelocityA, e->linearVelocityB, e->angularVelocityB };
		memcpy( velocities, hitVelocities, sizeof( hitVelocities ) );
		velocities += BX_HIT_VELOCITY_STRIDE;
		out += BX_CONTACT_EVENT_STRIDE;
		count += 1;
	}

	for ( int i = 0; i < events.endCount; ++i )
	{
		const b3ContactEndTouchEvent* e = events.endEvents + i;
		int bodyA = bxBodySlotFromShape( e->shapeIdA );
		int bodyB = bxBodySlotFromShape( e->shapeIdB );
		if ( bodyA == 0 || bodyB == 0 )
		{
			continue;
		}
		out[0] = 1.0f;
		out[1] = (float)bxDescSlotFromShape( e->shapeIdA );
		out[2] = (float)bxDescSlotFromShape( e->shapeIdB );
		out[3] = (float)bodyA;
		out[4] = (float)bodyB;
		out[12] = (float)bxShapeIndex( s_bodies + bodyA, e->shapeIdA );
		out[13] = (float)bxShapeIndex( s_bodies + bodyB, e->shapeIdB );
		memset( out + 5, 0, 7 * sizeof( float ) );
		out += BX_CONTACT_EVENT_STRIDE;
		count += 1;
	}

	s_contactEvents.count = count;
	return count;
}

/// Each record: [kind (0 begin, 1 end), sensorShapeDesc, visitorShapeDesc, sensorBody, visitorBody]
BX_EXPORT int bx_World_GetSensorEvents( int w )
{
	b3WorldId worldId = bxGetWorld( w );
	s_sensorEvents.count = 0;
	if ( B3_IS_NULL( worldId ) )
	{
		return 0;
	}
	b3SensorEvents events = b3World_GetSensorEvents( worldId );
	bxFloatBuffer_Reserve( &s_sensorEvents, ( events.beginCount + events.endCount ) * BX_SENSOR_EVENT_STRIDE );
	float* out = s_sensorEvents.data;
	int count = 0;
	for ( int i = 0; i < events.beginCount; ++i )
	{
		const b3SensorBeginTouchEvent* e = events.beginEvents + i;
		int bodyA = bxBodySlotFromShape( e->sensorShapeId );
		int bodyB = bxBodySlotFromShape( e->visitorShapeId );
		if ( bodyA == 0 || bodyB == 0 )
		{
			continue;
		}
		out[0] = 0.0f;
		out[1] = (float)bxDescSlotFromShape( e->sensorShapeId );
		out[2] = (float)bxDescSlotFromShape( e->visitorShapeId );
		out[3] = (float)bodyA;
		out[4] = (float)bodyB;
		out += BX_SENSOR_EVENT_STRIDE;
		count += 1;
	}
	for ( int i = 0; i < events.endCount; ++i )
	{
		const b3SensorEndTouchEvent* e = events.endEvents + i;
		int bodyA = bxBodySlotFromShape( e->sensorShapeId );
		int bodyB = bxBodySlotFromShape( e->visitorShapeId );
		if ( bodyA == 0 || bodyB == 0 )
		{
			continue;
		}
		out[0] = 1.0f;
		out[1] = (float)bxDescSlotFromShape( e->sensorShapeId );
		out[2] = (float)bxDescSlotFromShape( e->visitorShapeId );
		out[3] = (float)bodyA;
		out[4] = (float)bodyB;
		out += BX_SENSOR_EVENT_STRIDE;
		count += 1;
	}
	s_sensorEvents.count = count;
	return count;
}

// ---------------------------------------------------------------------------------------------
// Bodies
// ---------------------------------------------------------------------------------------------

/// type: 0 static, 1 kinematic, 2 dynamic
BX_EXPORT int bx_CreateBody( int w, int type, double px, double py, double pz, float qx, float qy, float qz, float qw, int isAwake )
{
	b3WorldId worldId = bxGetWorld( w );
	if ( B3_IS_NULL( worldId ) )
	{
		return 0;
	}
	int slot = bxAllocBody();
	bxBody* body = s_bodies + slot;
	b3BodyDef def = b3DefaultBodyDef();
	def.type = (b3BodyType)type;
	def.position = bxPos( px, py, pz );
	def.rotation = bxQuat( qx, qy, qz, qw );
	def.isAwake = isAwake != 0;
	def.userData = (void*)(intptr_t)slot;
	body->id = b3CreateBody( worldId, &def );
	body->world = w;
	body->alive = 1;
	return slot;
}

static void bxDestroyHelpers( bxBody* body )
{
	for ( int i = 0; i < body->helperCount; ++i )
	{
		if ( b3Body_IsValid( body->helpers[i].id ) )
		{
			b3DestroyBody( body->helpers[i].id );
		}
	}
	body->helperCount = 0;
}

// Holds a body's motion locks where the body is now: the lock joint keeps the position and the axis it is given, so it is
// placed again when the body is put somewhere else or its center of mass moves. The anchor sits at the center of mass, so
// the joint only sees small distances however far the body is from the origin, and a lock never turns the body.
static void bxPlaceMotionLock( bxBody* body )
{
	if ( B3_IS_NULL( body->lockJoint ) || b3Joint_IsValid( body->lockJoint ) == false )
	{
		return;
	}
	// rotations that take z to the free axis by turning the axes round, x to y to z or back
	b3Quat frame = b3Quat_identity;
	if ( body->lockFree != 2 )
	{
		float h = body->lockFree == 0 ? 0.5f : -0.5f;
		frame = ( b3Quat ){ { h, h, h }, 0.5f };
	}
	b3Body_SetTransform( body->lockAnchor, b3Body_GetWorldCenter( body->id ), frame );
	b3Transform local;
	local.p = b3Body_GetLocalCenter( body->id );
	local.q = b3NormalizeQuat( b3InvMulQuat( b3Body_GetRotation( body->id ), frame ) );
	b3Joint_SetLocalFrameB( body->lockJoint, local );
}

static void bxDestroyMotionLock( bxBody* body )
{
	// the joint goes with its anchor, and is gone already if Box3D destroyed the body
	if ( B3_IS_NON_NULL( body->lockAnchor ) && b3Body_IsValid( body->lockAnchor ) )
	{
		b3DestroyBody( body->lockAnchor );
	}
	body->lockAnchor = b3_nullBodyId;
	body->lockJoint = b3_nullJointId;
}

static void bxDescRelease( int slot );
BX_EXPORT void bx_ShapeDesc_Destroy( int slot );

static void bxReleaseBodyShapes( bxBody* body, int destroyShapes )
{
	if ( destroyShapes )
	{
		bxDestroyHelpers( body );
	}
	for ( int i = 0; i < body->shapeCount; ++i )
	{
		if ( destroyShapes && b3Shape_IsValid( body->shapes[i] ) )
		{
			b3DestroyShape( body->shapes[i], false );
		}
		int geomSlot = body->geomDescs[i];
		if ( geomSlot != body->shapeDescs[i] )
		{
			// a mesh baked for this body alone, nothing else refers to it
			bx_ShapeDesc_Destroy( geomSlot );
		}
		bxDescRelease( geomSlot );
	}
	body->shapeCount = 0;
}

BX_EXPORT void bx_DestroyBody( int slot )
{
	bxBody* body = bxGetBody( slot );
	if ( body == NULL )
	{
		return;
	}
	// b3DestroyBody destroys attached shapes and joints; free the geometry only once no shape can refer to it
	bxDestroyHelpers( body );
	bxDestroyMotionLock( body );
	if ( b3Body_IsValid( body->id ) )
	{
		b3DestroyBody( body->id );
	}
	bxReleaseBodyShapes( body, 0 );
	free( body->shapes );
	free( body->shapeDescs );
	free( body->geomDescs );
	free( body->helpers );
	memset( body, 0, sizeof( bxBody ) );
	s_freeBodies[s_freeBodyCount++] = slot;
}

#define BX_BODY( slot )                                                                                                          \
	bxBody* body = bxGetBody( slot );                                                                                            \
	if ( body == NULL || b3Body_IsValid( body->id ) == false )                                                                   \
	{                                                                                                                            \
		return;                                                                                                                  \
	}

#define BX_BODY_RET( slot, value )                                                                                               \
	bxBody* body = bxGetBody( slot );                                                                                            \
	if ( body == NULL || b3Body_IsValid( body->id ) == false )                                                                   \
	{                                                                                                                            \
		return value;                                                                                                            \
	}

BX_EXPORT void bx_Body_SetType( int slot, int type )
{
	BX_BODY( slot );
	b3Body_SetType( body->id, (b3BodyType)type );
}

BX_EXPORT int bx_Body_GetType( int slot )
{
	BX_BODY_RET( slot, 0 );
	return (int)b3Body_GetType( body->id );
}

BX_EXPORT void bx_Body_SetTransform( int slot, double px, double py, double pz, float qx, float qy, float qz, float qw )
{
	BX_BODY( slot );
	b3Body_SetTransform( body->id, bxPos( px, py, pz ), bxQuat( qx, qy, qz, qw ) );
	bxPlaceMotionLock( body );
	if ( body->helperCount > 0 )
	{
		b3WorldTransform xf;
		xf.p = bxPos( px, py, pz );
		xf.q = bxTransform( 0.0f, 0.0f, 0.0f, qx, qy, qz, qw ).q;
		for ( int i = 0; i < body->helperCount; ++i )
		{
			if ( b3Body_IsValid( body->helpers[i].id ) )
			{
				b3WorldTransform h = b3MulWorldTransforms( xf, body->helpers[i].local );
				b3Body_SetTransform( body->helpers[i].id, h.p, h.q );
			}
		}
	}
}

/// scratch: [px, py, pz, qx, qy, qz, qw]; scratchF64: [px, py, pz], the position as the build holds it
BX_EXPORT void bx_Body_GetTransform( int slot )
{
	BX_BODY( slot );
	b3WorldTransform xf = b3Body_GetTransform( body->id );
	s_scratch[0] = (float)xf.p.x;
	s_scratch[1] = (float)xf.p.y;
	s_scratch[2] = (float)xf.p.z;
	bxWriteQuat( 3, xf.q );
	s_scratchF64[0] = xf.p.x;
	s_scratchF64[1] = xf.p.y;
	s_scratchF64[2] = xf.p.z;
}

BX_EXPORT void bx_Body_SetTargetTransform( int slot, double px, double py, double pz, float qx, float qy, float qz, float qw,
										   float dt )
{
	BX_BODY( slot );
	b3WorldTransform xf;
	xf.p = bxPos( px, py, pz );
	xf.q = bxTransform( 0.0f, 0.0f, 0.0f, qx, qy, qz, qw ).q;
	b3Body_SetTargetTransform( body->id, xf, dt, true );
}

BX_EXPORT void bx_Body_SetLinearVelocity( int slot, float x, float y, float z )
{
	BX_BODY( slot );
	b3Body_SetLinearVelocity( body->id, bxVec3( x, y, z ) );
}

BX_EXPORT void bx_Body_GetLinearVelocity( int slot )
{
	BX_BODY( slot );
	bxWriteVec3( 0, b3Body_GetLinearVelocity( body->id ) );
}

BX_EXPORT void bx_Body_SetAngularVelocity( int slot, float x, float y, float z )
{
	BX_BODY( slot );
	b3Body_SetAngularVelocity( body->id, bxVec3( x, y, z ) );
}

BX_EXPORT void bx_Body_GetAngularVelocity( int slot )
{
	BX_BODY( slot );
	bxWriteVec3( 0, b3Body_GetAngularVelocity( body->id ) );
}

BX_EXPORT void bx_Body_SetLinearDamping( int slot, float damping )
{
	BX_BODY( slot );
	b3Body_SetLinearDamping( body->id, damping );
}

BX_EXPORT float bx_Body_GetLinearDamping( int slot )
{
	BX_BODY_RET( slot, 0.0f );
	return b3Body_GetLinearDamping( body->id );
}

BX_EXPORT void bx_Body_SetAngularDamping( int slot, float damping )
{
	BX_BODY( slot );
	b3Body_SetAngularDamping( body->id, damping );
}

BX_EXPORT float bx_Body_GetAngularDamping( int slot )
{
	BX_BODY_RET( slot, 0.0f );
	return b3Body_GetAngularDamping( body->id );
}

BX_EXPORT void bx_Body_SetGravityScale( int slot, float scale )
{
	BX_BODY( slot );
	b3Body_SetGravityScale( body->id, scale );
}

BX_EXPORT float bx_Body_GetGravityScale( int slot )
{
	BX_BODY_RET( slot, 1.0f );
	return b3Body_GetGravityScale( body->id );
}

BX_EXPORT void bx_Body_ApplyForce( int slot, float fx, float fy, float fz, double px, double py, double pz )
{
	BX_BODY( slot );
	b3Body_ApplyForce( body->id, bxVec3( fx, fy, fz ), bxPos( px, py, pz ), true );
}

BX_EXPORT void bx_Body_ApplyForceToCenter( int slot, float fx, float fy, float fz )
{
	BX_BODY( slot );
	b3Body_ApplyForceToCenter( body->id, bxVec3( fx, fy, fz ), true );
}

BX_EXPORT void bx_Body_ApplyTorque( int slot, float x, float y, float z )
{
	BX_BODY( slot );
	b3Body_ApplyTorque( body->id, bxVec3( x, y, z ), true );
}

BX_EXPORT void bx_Body_ApplyLinearImpulse( int slot, float ix, float iy, float iz, double px, double py, double pz )
{
	BX_BODY( slot );
	b3Body_ApplyLinearImpulse( body->id, bxVec3( ix, iy, iz ), bxPos( px, py, pz ), true );
}

BX_EXPORT void bx_Body_ApplyLinearImpulseToCenter( int slot, float ix, float iy, float iz )
{
	BX_BODY( slot );
	b3Body_ApplyLinearImpulseToCenter( body->id, bxVec3( ix, iy, iz ), true );
}

BX_EXPORT void bx_Body_ApplyAngularImpulse( int slot, float x, float y, float z )
{
	BX_BODY( slot );
	b3Body_ApplyAngularImpulse( body->id, bxVec3( x, y, z ), true );
}

BX_EXPORT void bx_Body_SetAwake( int slot, int awake )
{
	BX_BODY( slot );
	b3Body_SetAwake( body->id, awake != 0 );
}

BX_EXPORT int bx_Body_IsAwake( int slot )
{
	BX_BODY_RET( slot, 0 );
	return b3Body_IsAwake( body->id ) ? 1 : 0;
}

BX_EXPORT void bx_Body_EnableSleep( int slot, int flag )
{
	BX_BODY( slot );
	b3Body_EnableSleep( body->id, flag != 0 );
}

BX_EXPORT void bx_Body_SetBullet( int slot, int flag )
{
	BX_BODY( slot );
	b3Body_SetBullet( body->id, flag != 0 );
}

// Continuous collision for this body alone (wasm/patches/0002). The world's switch still applies.
BX_EXPORT void bx_Body_EnableContinuous( int slot, int flag )
{
	BX_BODY( slot );
	b3Body_EnableContinuous( body->id, flag != 0 );
}

BX_EXPORT int bx_Body_IsContinuousEnabled( int slot )
{
	BX_BODY_RET( slot, 0 );
	return b3Body_IsContinuousEnabled( body->id ) ? 1 : 0;
}

// A body swept against sweep targets alone (wasm/patches/0009), after the broad phase is refit, in place of its
// continuous collision: a car that must not pass through the thin posts that yield before it, at a fraction of what
// sweeping it against everything costs. With no target near it the body steps as if it were not swept.
BX_EXPORT void bx_Body_SetSweepTargetsOnly( int slot, int flag )
{
	BX_BODY( slot );
	b3Body_SetSweepTargetsOnly( body->id, flag != 0 );
}

BX_EXPORT int bx_Body_IsSweepTargetsOnly( int slot )
{
	BX_BODY_RET( slot, 0 );
	return b3Body_IsSweepTargetsOnly( body->id ) ? 1 : 0;
}

// A kinematic or dynamic body that the bodies swept against sweep targets alone see (wasm/patches/0009)
BX_EXPORT void bx_Body_SetSweepTarget( int slot, int flag )
{
	BX_BODY( slot );
	b3Body_SetSweepTarget( body->id, flag != 0 );
}

BX_EXPORT int bx_Body_IsSweepTarget( int slot )
{
	BX_BODY_RET( slot, 0 );
	return b3Body_IsSweepTarget( body->id ) ? 1 : 0;
}

// The fat AABB margin of the body's shapes (wasm/patches/0008), m: how far each may move past its bounds before the
// broad phase moves its proxy. Zero, the default, leaves each shape its own, an eighth of its extent up to 5 cm. A fast
// body of many small shapes moves every proxy every step at the default; a wider margin moves them seldom, and finds
// pairs sooner. The world steps the same either way: a pair touches only when its shapes do.
BX_EXPORT void bx_Body_SetAabbMargin( int slot, float margin )
{
	BX_BODY( slot );
	b3Body_SetAabbMargin( body->id, margin > 0.0f ? margin : 0.0f );
}

BX_EXPORT float bx_Body_GetAabbMargin( int slot )
{
	BX_BODY_RET( slot, 0.0f );
	return b3Body_GetAabbMargin( body->id );
}

// Continuous collision's safety factor: a shape is swept once it moves further in a step than this fraction of its
// smallest extent. Smaller is safer and can hitch; Box3D's default is 0.5 and it recommends [0.01, 0.5].
BX_EXPORT void bx_Body_SetSafetyFactor( int slot, float safetyFactor )
{
	BX_BODY( slot );
	b3Body_SetSafetyFactor( body->id, safetyFactor > 0.0f ? safetyFactor : 0.0f );
}

BX_EXPORT float bx_Body_GetSafetyFactor( int slot )
{
	BX_BODY_RET( slot, 0.0f );
	return b3Body_GetSafetyFactor( body->id );
}

/// The velocity of the world point (px, py, pz) moving with the body, to scratch[0..2].
BX_EXPORT void bx_Body_GetPointVelocity( int slot, double px, double py, double pz )
{
	BX_BODY( slot );
	bxWriteVec3( 0, b3Body_GetWorldPointVelocity( body->id, bxPos( px, py, pz ) ) );
}

/// The world point (px, py, pz) in the body's frame, to scratch[0..2].
BX_EXPORT void bx_Body_GetLocalPoint( int slot, double px, double py, double pz )
{
	BX_BODY( slot );
	bxWriteVec3( 0, b3Body_GetLocalPoint( body->id, bxPos( px, py, pz ) ) );
}

// Crushable contacts for the body's shape i (wasm/patches/0003): each of its contacts pushes with at most maxForce
// newtons, and a plastic one keeps its overlap instead of pushing out. A maxForce of zero or less makes it rigid.
BX_EXPORT void bx_Body_SetShapeCrush( int slot, int index, float maxForce, int plastic )
{
	BX_BODY( slot );
	if ( index < 0 || index >= body->shapeCount || b3Shape_IsValid( body->shapes[index] ) == false )
	{
		return;
	}
	b3Shape_SetCrushLimit( body->shapes[index], maxForce, plastic != 0 );
}

/// scratch: [maxForce, plastic] for the body's shape i, zeros when it is rigid or there is no such shape.
BX_EXPORT void bx_Body_GetShapeCrush( int slot, int index )
{
	s_scratch[0] = 0.0f;
	s_scratch[1] = 0.0f;
	BX_BODY( slot );
	if ( index < 0 || index >= body->shapeCount || b3Shape_IsValid( body->shapes[index] ) == false )
	{
		return;
	}
	s_scratch[0] = b3Shape_GetCrushLimit( body->shapes[index] );
	s_scratch[1] = b3Shape_IsCrushPlastic( body->shapes[index] ) ? 1.0f : 0.0f;
}

// ---------------------------------------------------------------------------------------------
// Contact readback
// ---------------------------------------------------------------------------------------------

static bxFloatBuffer s_bodyContacts;
static b3ContactData* s_contactData;
static int s_contactDataCapacity;

#define BX_BODY_CONTACT_STRIDE 48
#define BX_BODY_CONTACT_POINT_STRIDE 9

BX_EXPORT float* bx_BodyContactsPtr( void )
{
	return s_bodyContacts.data;
}

// Each record's points as [x, y, z] doubles, room for four to a record, beside the float records
#define BX_BODY_CONTACT_POINTS_STRIDE ( 3 * B3_MAX_MANIFOLD_POINTS )
static bxDoubleBuffer s_bodyContactPoints;

BX_EXPORT double* bx_BodyContactPointsF64Ptr( void )
{
	return s_bodyContactPoints.data;
}

/// The index of shapeId among the body's shapes, or -1.
static int bxShapeIndex( const bxBody* body, b3ShapeId shapeId )
{
	for ( int i = 0; i < body->shapeCount; ++i )
	{
		if ( B3_ID_EQUALS( body->shapes[i], shapeId ) )
		{
			return i;
		}
	}
	return -1;
}

/// The material index a contact point meets on a mesh or height field shape: the triangle's for a mesh, its cell's
/// for a height field, as the description was given them. 0 for anything else, or a shape without materials.
static int bxContactMaterial( const bxBody* body, int shapeIndex, int triangleIndex )
{
	if ( body == NULL || shapeIndex < 0 || triangleIndex < 0 )
	{
		return 0;
	}
	int geomSlot = body->geomDescs[shapeIndex];
	if ( geomSlot <= 0 || geomSlot >= s_descCount || s_descs[geomSlot].alive == 0 )
	{
		return 0;
	}
	const bxShapeDesc* geom = s_descs + geomSlot;
	if ( geom->kind == bx_heightFieldDesc && geom->heightField != NULL )
	{
		const uint8_t* cells = b3GetHeightFieldMaterialIndices( geom->heightField );
		return cells != NULL ? cells[triangleIndex >> 1] : 0;
	}
	if ( geom->kind == bx_meshDesc && geom->mesh != NULL )
	{
		const uint8_t* triangles = b3GetMeshMaterialIndices( geom->mesh );
		return triangles != NULL ? triangles[triangleIndex] : 0;
	}
	return 0;
}

/// Every touching contact manifold on the body, as the body feels it, written from bx_BodyContactsPtr. Speculative
/// points are included; a point that carried no impulse this step has a total normal impulse of zero.
/// Each record, 48 floats:
///   [0] this body's shape index, [1] the other body's slot (0 if none), [2] the other body's shape index (-1 if
///   unknown), [3] the other shape's description slot, [4..6] the unit normal along which the other shape pushes this
///   body, [7..9] the friction impulse on this body and [10] the twist impulse about the normal, both of the last
///   substep, [11] the point count (1 to 4),
///   then 4 points of 9: [x, y, z] in world space, separation (negative if penetrating), normal impulse of the last
///   substep (so the force is that over the substep), Box3D's total normal impulse (summed over every solver pass
///   of every substep, so not a physical impulse: nonzero means the point carried load this step), relative normal
///   velocity before the solve (negative when approaching), the triangle index on a mesh or height field (-1 if
///   none), and the material index there.
BX_EXPORT int bx_Body_GetContacts( int slot )
{
	s_bodyContacts.count = 0;
	BX_BODY_RET( slot, 0 );

	int capacity = b3Body_GetContactCapacity( body->id );
	if ( capacity > s_contactDataCapacity )
	{
		s_contactDataCapacity = capacity;
		s_contactData = (b3ContactData*)realloc( s_contactData, (size_t)capacity * sizeof( b3ContactData ) );
	}
	int contactCount = capacity > 0 ? b3Body_GetContactData( body->id, s_contactData, capacity ) : 0;

	int manifoldTotal = 0;
	for ( int i = 0; i < contactCount; ++i )
	{
		manifoldTotal += s_contactData[i].manifoldCount;
	}
	bxFloatBuffer_Reserve( &s_bodyContacts, manifoldTotal * BX_BODY_CONTACT_STRIDE );

	bxDoubleBuffer_Reserve( &s_bodyContactPoints, manifoldTotal * BX_BODY_CONTACT_POINTS_STRIDE );
	b3Pos center = b3Body_GetWorldCenter( body->id );
	float* out = s_bodyContacts.data;
	double* outPoints = s_bodyContactPoints.data;
	int count = 0;
	for ( int i = 0; i < contactCount; ++i )
	{
		const b3ContactData* data = s_contactData + i;
		int selfIsA = B3_ID_EQUALS( b3Shape_GetBody( data->shapeIdA ), body->id );
		b3ShapeId selfShape = selfIsA ? data->shapeIdA : data->shapeIdB;
		b3ShapeId otherShape = selfIsA ? data->shapeIdB : data->shapeIdA;
		int otherSlot = bxBodySlotFromShape( otherShape );
		const bxBody* other =
			otherSlot > 0 && otherSlot < s_bodyCount && s_bodies[otherSlot].alive ? s_bodies + otherSlot : NULL;
		int selfIndex = bxShapeIndex( body, selfShape );
		int otherIndex = other != NULL ? bxShapeIndex( other, otherShape ) : -1;
		// Box3D's normal points from shape A to shape B, and the friction and twist impulses act positively on B.
		float sign = selfIsA ? -1.0f : 1.0f;

		for ( int m = 0; m < data->manifoldCount; ++m )
		{
			const b3Manifold* manifold = data->manifolds + m;
			memset( out, 0, BX_BODY_CONTACT_STRIDE * sizeof( float ) );
			memset( outPoints, 0, BX_BODY_CONTACT_POINTS_STRIDE * sizeof( double ) );
			out[0] = (float)selfIndex;
			out[1] = (float)( other != NULL ? otherSlot : 0 );
			out[2] = (float)otherIndex;
			out[3] = (float)bxDescSlotFromShape( otherShape );
			out[4] = sign * manifold->normal.x;
			out[5] = sign * manifold->normal.y;
			out[6] = sign * manifold->normal.z;
			out[7] = sign * manifold->frictionImpulse.x;
			out[8] = sign * manifold->frictionImpulse.y;
			out[9] = sign * manifold->frictionImpulse.z;
			out[10] = manifold->twistImpulse;
			out[11] = (float)manifold->pointCount;
			for ( int p = 0; p < manifold->pointCount; ++p )
			{
				const b3ManifoldPoint* mp = manifold->points + p;
				float* po = out + 12 + p * BX_BODY_CONTACT_POINT_STRIDE;
				b3Pos point = b3OffsetPos( center, selfIsA ? mp->anchorA : mp->anchorB );
				po[0] = (float)point.x;
				po[1] = (float)point.y;
				po[2] = (float)point.z;
				outPoints[3 * p + 0] = point.x;
				outPoints[3 * p + 1] = point.y;
				outPoints[3 * p + 2] = point.z;
				po[3] = mp->separation;
				po[4] = mp->normalImpulse;
				po[5] = mp->totalNormalImpulse;
				po[6] = mp->normalVelocity;
				po[7] = (float)mp->triangleIndex;
				po[8] = (float)bxContactMaterial( other, otherIndex, mp->triangleIndex );
			}
			out += BX_BODY_CONTACT_STRIDE;
			outPoints += BX_BODY_CONTACT_POINTS_STRIDE;
			count += 1;
		}
	}
	s_bodyContacts.count = count;
	return count;
}

BX_EXPORT void bx_Body_AllowFastRotation( int slot, int flag )
{
	BX_BODY( slot );
	b3Body_AllowFastRotation( body->id, flag != 0 );
}

/// Locks the body's motion along (l) and about (a) the world's axes, replacing the locks it had. A linear lock holds the
/// body's center of mass where it is now on that axis. Locking two angular axes leaves it turning about the third alone,
/// and all three fix its rotation. Box3D has no lock for one angular axis alone, so that one is left out: returns 1 when
/// every lock asked for is held, 0 otherwise. bx_Body_SetTransform moves a locked body, and it is held where it is put.
BX_EXPORT int bx_Body_SetMotionLocks( int slot, int lx, int ly, int lz, int ax, int ay, int az )
{
	BX_BODY_RET( slot, 0 );
	int linear = ( lx ? 1 : 0 ) | ( ly ? 2 : 0 ) | ( lz ? 4 : 0 );
	int angular = ( ax ? 1 : 0 ) | ( ay ? 2 : 0 ) | ( az ? 4 : 0 );
	int angularCount = ( ax ? 1 : 0 ) + ( ay ? 1 : 0 ) + ( az ? 1 : 0 );
	int held = angularCount != 1;
	if ( held == 0 )
	{
		angular = 0;
	}
	int locks = linear | ( angular << 3 );
	if ( locks == body->locks )
	{
		return held;
	}

	bxDestroyMotionLock( body );
	body->locks = locks;
	b3Body_SetFixedRotation( body->id, angularCount == 3 );

	int axisLock = angularCount == 2;
	if ( linear != 0 || axisLock )
	{
		body->lockFree = axisLock ? ( ax == 0 ? 0 : ay == 0 ? 1 : 2 ) : 2;
		b3WorldId worldId = bxGetWorld( body->world );
		b3BodyDef anchorDef = b3DefaultBodyDef();
		anchorDef.position = b3Body_GetWorldCenter( body->id );
		body->lockAnchor = b3CreateBody( worldId, &anchorDef );

		// the anchor's x, y and z are the world axes one, two and three after the free one
		b3MotionLockJointDef def = b3DefaultMotionLockJointDef();
		def.base.bodyIdA = body->lockAnchor;
		def.base.bodyIdB = body->id;
		def.lockLinearX = ( linear >> ( ( body->lockFree + 1 ) % 3 ) ) & 1;
		def.lockLinearY = ( linear >> ( ( body->lockFree + 2 ) % 3 ) ) & 1;
		def.lockLinearZ = ( linear >> body->lockFree ) & 1;
		def.lockAngularXY = axisLock != 0;
		body->lockJoint = b3CreateMotionLockJoint( worldId, &def );
		bxPlaceMotionLock( body );
	}
	return held;
}

/// Pushes the body's convex shapes, sensors aside, up out of water: the weight of the water each one displaces, at its
/// submerged part's center, and drag. The water's surface goes through (px, py, pz) with the normal (nx, ny, nz) out of
/// it. density is the water's in kg/m^3, (vx, vy, vz) its current, and the drags are in 1/s. The force lasts one step, so
/// call it before each; before the world's first step it does nothing.
BX_EXPORT void bx_Body_ApplyBuoyancy( int slot, float nx, float ny, float nz, double px, double py, double pz, float density,
									  float vx, float vy, float vz, float linearDrag, float angularDrag, int wake )
{
	BX_BODY( slot );
	b3Vec3 normal = b3Normalize( bxVec3( nx, ny, nz ) );
	if ( b3LengthSquared( normal ) == 0.0f )
	{
		return;
	}
	for ( int i = 0; i < body->shapeCount; ++i )
	{
		if ( b3Shape_IsValid( body->shapes[i] ) && b3Shape_IsSensor( body->shapes[i] ) == false )
		{
			b3Shape_ApplyBuoyancy( body->shapes[i], normal, bxPos( px, py, pz ), density, bxVec3( vx, vy, vz ), linearDrag,
								   angularDrag, wake != 0 );
		}
	}
}

/// Blows on the body's convex shapes, sensors aside, for one step: wind is its velocity, drag how much of the shape's own
/// velocity counts against it, lift the part of the force across the wind. Box3D clamps the force so it stays stable.
BX_EXPORT void bx_Body_ApplyWind( int slot, float wx, float wy, float wz, float drag, float lift, int wake )
{
	BX_BODY( slot );
	for ( int i = 0; i < body->shapeCount; ++i )
	{
		if ( b3Shape_IsValid( body->shapes[i] ) && b3Shape_IsSensor( body->shapes[i] ) == false )
		{
			b3Shape_ApplyWind( body->shapes[i], bxVec3( wx, wy, wz ), drag, lift, wake != 0 );
		}
	}
}

/// scratch: [minx, miny, minz, maxx, maxy, maxz]
BX_EXPORT void bx_Body_GetAABB( int slot )
{
	BX_BODY( slot );
	b3AABB aabb = b3Body_ComputeAABB( body->id );
	bxWriteVec3( 0, aabb.lowerBound );
	bxWriteVec3( 3, aabb.upperBound );
}

/// Mass data the body's shapes would give it, whatever its type. Box3D keeps mass 0 on static and kinematic bodies,
/// while Havok reports the shape mass for every body, so the plugin uses this for its mass property getters.
/// scratch: [mass, cx, cy, cz, ixx, iyy, izz, ixy, ixz, iyz]
BX_EXPORT void bx_Body_ComputeShapeMassData( int slot )
{
	memset( s_scratch, 0, 10 * sizeof( float ) );
	bxBody* body = bxGetBody( slot );
	if ( body == NULL || b3Body_IsValid( body->id ) == false )
	{
		return;
	}
	float mass = 0.0f;
	b3Vec3 center = b3Vec3_zero;
	for ( int i = 0; i < body->shapeCount; ++i )
	{
		if ( b3Shape_IsValid( body->shapes[i] ) == false )
		{
			continue;
		}
		b3MassData md = b3Shape_ComputeMassData( body->shapes[i] );
		mass += md.mass;
		center = b3MulAdd( center, md.mass, md.center );
	}
	if ( mass <= 0.0f )
	{
		return;
	}
	center = b3MulSV( 1.0f / mass, center );
	// parallel axis theorem: shift each shape's inertia to the combined center of mass
	b3Matrix3 inertia = b3Mat3_zero;
	for ( int i = 0; i < body->shapeCount; ++i )
	{
		if ( b3Shape_IsValid( body->shapes[i] ) == false )
		{
			continue;
		}
		b3MassData md = b3Shape_ComputeMassData( body->shapes[i] );
		b3Vec3 d = b3Sub( md.center, center );
		float dd = b3Dot( d, d );
		inertia = b3AddMM( inertia, md.inertia );
		inertia.cx.x += md.mass * ( dd - d.x * d.x );
		inertia.cy.y += md.mass * ( dd - d.y * d.y );
		inertia.cz.z += md.mass * ( dd - d.z * d.z );
		inertia.cy.x -= md.mass * d.x * d.y;
		inertia.cx.y -= md.mass * d.x * d.y;
		inertia.cz.x -= md.mass * d.x * d.z;
		inertia.cx.z -= md.mass * d.x * d.z;
		inertia.cz.y -= md.mass * d.y * d.z;
		inertia.cy.z -= md.mass * d.y * d.z;
	}
	s_scratch[0] = mass;
	bxWriteVec3( 1, center );
	s_scratch[4] = inertia.cx.x;
	s_scratch[5] = inertia.cy.y;
	s_scratch[6] = inertia.cz.z;
	s_scratch[7] = inertia.cy.x;
	s_scratch[8] = inertia.cz.x;
	s_scratch[9] = inertia.cz.y;
}

/// scratch: [mass, cx, cy, cz, ixx, iyy, izz, ixy, ixz, iyz], the inertia tensor about the center of mass
BX_EXPORT void bx_Body_GetMassData( int slot )
{
	BX_BODY( slot );
	b3MassData md = b3Body_GetMassData( body->id );
	s_scratch[0] = md.mass;
	bxWriteVec3( 1, md.center );
	s_scratch[4] = md.inertia.cx.x;
	s_scratch[5] = md.inertia.cy.y;
	s_scratch[6] = md.inertia.cz.z;
	s_scratch[7] = md.inertia.cy.x;
	s_scratch[8] = md.inertia.cz.x;
	s_scratch[9] = md.inertia.cz.y;
}

/// Full symmetric inertia tensor, needed for Babylon mass properties with an inertia orientation.
BX_EXPORT void bx_Body_SetMassDataFull( int slot, float mass, float cx, float cy, float cz, float ixx, float iyy, float izz,
										float ixy, float ixz, float iyz )
{
	BX_BODY( slot );
	b3MassData md;
	md.mass = mass;
	md.center = bxVec3( cx, cy, cz );
	md.inertia.cx = bxVec3( ixx, ixy, ixz );
	md.inertia.cy = bxVec3( ixy, iyy, iyz );
	md.inertia.cz = bxVec3( ixz, iyz, izz );
	b3Body_SetMassData( body->id, md );
	bxPlaceMotionLock( body );
}

BX_EXPORT void bx_Body_SetMassData( int slot, float mass, float cx, float cy, float cz, float ixx, float iyy, float izz )
{
	bx_Body_SetMassDataFull( slot, mass, cx, cy, cz, ixx, iyy, izz, 0.0f, 0.0f, 0.0f );
}

/// scratch: [lx, ly, lz, ax, ay, az], 1 where the motion is locked
BX_EXPORT void bx_Body_GetMotionLocks( int slot )
{
	BX_BODY( slot );
	for ( int i = 0; i < 6; ++i )
	{
		s_scratch[i] = ( body->locks >> i ) & 1 ? 1.0f : 0.0f;
	}
}

BX_EXPORT void bx_Body_ApplyMassFromShapes( int slot )
{
	BX_BODY( slot );
	b3Body_ApplyMassFromShapes( body->id );
	bxPlaceMotionLock( body );
}

BX_EXPORT int bx_Body_GetShapeCount( int slot )
{
	BX_BODY_RET( slot, 0 );
	return body->shapeCount;
}

/// Gives the body a feature key, an integer from 1 to 2^44 - 1 passed as a double, and each of its shapes, now and when
/// it is next shaped, the key (key << 20) | its index in the body. A moving shape's new contacts are made in the order
/// of these keys, continuous collision sweeps in that order and a closest cast's tie goes to the lower key, so statics
/// keyed by what they are (a cell, a piece) give the same contacts in the same order however and whenever they were
/// made. Keys must differ between bodies a moving shape can reach. 0 takes the key off.
BX_EXPORT void bx_Body_SetFeatureKey( int slot, double key )
{
	BX_BODY( slot );
	uint64_t bodyKey = key >= 1.0 && key < 17592186044416.0 ? (uint64_t)key : 0;
	body->featureKey = bodyKey;
	for ( int i = 0; i < body->shapeCount; ++i )
	{
		if ( b3Shape_IsValid( body->shapes[i] ) )
		{
			b3Shape_SetFeatureKey( body->shapes[i], bodyKey == 0 ? 0 : ( bodyKey << BX_FEATURE_INDEX_BITS ) | (uint64_t)i );
		}
	}
}

BX_EXPORT double bx_Body_GetFeatureKey( int slot )
{
	BX_BODY_RET( slot, 0.0 );
	return (double)body->featureKey;
}

static b3ShapeId bxBodyShape( int slot, int index );

/// Shape `index`'s own feature key, as Box3D orders by it, passed as a double: exact up to 2^53.
BX_EXPORT double bx_Body_GetShapeFeatureKey( int slot, int index )
{
	b3ShapeId shapeId = bxBodyShape( slot, index );
	return B3_IS_NULL( shapeId ) ? 0.0 : (double)b3Shape_GetFeatureKey( shapeId );
}

/// Begin/end touch events and hit events are enabled separately so a body only pays for the events it asked for.
BX_EXPORT void bx_Body_SetEventFlags( int slot, int contactEvents, int hitEvents )
{
	BX_BODY( slot );
	body->contactEvents = contactEvents != 0;
	body->hitEvents = hitEvents != 0;
	for ( int i = 0; i < body->shapeCount; ++i )
	{
		if ( b3Shape_IsValid( body->shapes[i] ) )
		{
			b3Shape_EnableContactEvents( body->shapes[i], body->contactEvents != 0 );
			b3Shape_EnableHitEvents( body->shapes[i], body->hitEvents != 0 );
		}
	}
}

/// Bit 1: begin/end touch events, bit 2: hit events.
BX_EXPORT int bx_Body_GetEventFlags( int slot )
{
	BX_BODY_RET( slot, 0 );
	return ( body->contactEvents ? 1 : 0 ) | ( body->hitEvents ? 2 : 0 );
}

BX_EXPORT void bx_Body_EnableContactEvents( int slot, int flag )
{
	bx_Body_SetEventFlags( slot, flag, flag );
}

// ---------------------------------------------------------------------------------------------
// Shape descriptions
// ---------------------------------------------------------------------------------------------

static int bxNewDesc( int kind )
{
	int slot = bxAllocDesc();
	bxShapeDesc* desc = s_descs + slot;
	desc->kind = kind;
	desc->alive = 1;
	desc->friction = 0.5f;
	desc->restitution = 0.0f;
	desc->density = 1000.0f;
	desc->categoryBits = B3_DEFAULT_CATEGORY_BITS;
	desc->maskBits = B3_DEFAULT_MASK_BITS;
	desc->meshScale = b3Vec3_one;
	desc->invokeContactCreation = 1;
	return slot;
}

BX_EXPORT int bx_ShapeDesc_CreateSphere( float cx, float cy, float cz, float radius )
{
	int slot = bxNewDesc( bx_sphereDesc );
	s_descs[slot].sphere.center = bxVec3( cx, cy, cz );
	s_descs[slot].sphere.radius = radius;
	return slot;
}

BX_EXPORT int bx_ShapeDesc_CreateCapsule( float ax, float ay, float az, float bx, float by, float bz, float radius )
{
	int slot = bxNewDesc( bx_capsuleDesc );
	s_descs[slot].capsule.center1 = bxVec3( ax, ay, az );
	s_descs[slot].capsule.center2 = bxVec3( bx, by, bz );
	s_descs[slot].capsule.radius = radius;
	return slot;
}

/// Box with half extents, local center and rotation baked into the hull.
BX_EXPORT int bx_ShapeDesc_CreateBox( float hx, float hy, float hz, float px, float py, float pz, float qx, float qy, float qz,
									  float qw )
{
	b3BoxHull box = b3MakeTransformedBoxHull( hx, hy, hz, bxTransform( px, py, pz, qx, qy, qz, qw ) );
	b3HullData* hull = b3CloneHull( &box.base );
	if ( hull == NULL )
	{
		return 0;
	}
	int slot = bxNewDesc( bx_hullDesc );
	s_descs[slot].hull = hull;
	return slot;
}

/// Tessellated cylinder along the local y axis, then transformed.
BX_EXPORT int bx_ShapeDesc_CreateCylinder( float height, float radius, int sides, float px, float py, float pz, float qx, float qy,
										   float qz, float qw )
{
	b3HullData* base = b3CreateCylinder( height, radius, 0.0f, sides );
	if ( base == NULL )
	{
		return 0;
	}
	b3HullData* hull = b3CloneAndTransformHull( base, bxTransform( px, py, pz, qx, qy, qz, qw ), b3Vec3_one );
	b3DestroyHull( base );
	if ( hull == NULL )
	{
		return 0;
	}
	int slot = bxNewDesc( bx_hullDesc );
	s_descs[slot].hull = hull;
	return slot;
}

/// A hull of the points, or NULL. Box3D hulls are limited to 128 vertices, faces and edges. Dense meshes (a torus knot,
/// a sphere) blow the edge budget long before the vertex budget, so simplify progressively until the builder accepts it.
static b3HullData* bxCreateHull( const float* points, int pointCount )
{
	static const int s_vertexBudgets[] = { 40, 28, 20, 14, 10, 8 };
	b3HullData* hull = NULL;
	for ( int i = 0; i < (int)( sizeof( s_vertexBudgets ) / sizeof( s_vertexBudgets[0] ) ) && hull == NULL; ++i )
	{
		hull = b3CreateHull( (const b3Vec3*)points, pointCount, s_vertexBudgets[i] );
	}
	return hull;
}

/// points: pointCount * 3 floats
BX_EXPORT int bx_ShapeDesc_CreateHull( const float* points, int pointCount )
{
	b3HullData* hull = bxCreateHull( points, pointCount );
	if ( hull == NULL )
	{
		return 0;
	}
	int slot = bxNewDesc( bx_hullDesc );
	s_descs[slot].hull = hull;
	return slot;
}

/// vertices: vertexCount * 3 floats, indices: triangleCount * 3 ints
BX_EXPORT int bx_ShapeDesc_CreateMesh( const float* vertices, int vertexCount, const int* indices, int triangleCount, float sx,
									   float sy, float sz, int clockwise, int weld )
{
	b3MeshDef def = { 0 };
	def.vertices = (b3Vec3*)vertices;
	def.vertexCount = vertexCount;
	def.indices = (int32_t*)indices;
	def.triangleCount = triangleCount;
	def.identifyEdges = true;
	def.clockWiseWinding = clockwise != 0;
	def.weldVertices = weld != 0;
	def.weldTolerance = 0.001f;
	b3MeshData* mesh = b3CreateMesh( &def, NULL, 0 );
	if ( mesh == NULL )
	{
		return 0;
	}
	int slot = bxNewDesc( bx_meshDesc );
	s_descs[slot].mesh = mesh;
	s_descs[slot].meshScale = bxVec3( sx, sy, sz );
	return slot;
}

/// heights: countX * countZ floats indexed [z * countX + x]
/// materials: (countX - 1) * (countZ - 1) cell material indices indexed [z * (countX - 1) + x], or NULL for every cell 0.
/// A cell of B3_HEIGHT_FIELD_HOLE (255) is a hole: nothing collides with it and rays pass through. Box3D copies them.
BX_EXPORT int bx_ShapeDesc_CreateHeightField( const float* heights, const unsigned char* materials, int countX, int countZ,
											  float sx, float sy, float sz, int clockwise, float ox, float oy, float oz )
{
	float minHeight = heights[0];
	float maxHeight = heights[0];
	for ( int i = 1; i < countX * countZ; ++i )
	{
		if ( heights[i] < minHeight )
		{
			minHeight = heights[i];
		}
		if ( heights[i] > maxHeight )
		{
			maxHeight = heights[i];
		}
	}
	if ( maxHeight - minHeight < 0.001f )
	{
		maxHeight = minHeight + 0.001f;
	}
	b3HeightFieldDef def = { 0 };
	def.heights = (float*)heights;
	def.materialIndices = (uint8_t*)materials;
	def.countX = countX;
	def.countZ = countZ;
	def.scale = bxVec3( sx, sy, sz );
	def.globalMinimumHeight = minHeight;
	def.globalMaximumHeight = maxHeight;
	def.clockwiseWinding = clockwise != 0;
	b3HeightFieldData* hf = b3CreateHeightField( &def );
	if ( hf == NULL )
	{
		return 0;
	}
	int slot = bxNewDesc( bx_heightFieldDesc );
	s_descs[slot].heightField = hf;
	s_descs[slot].offset = bxVec3( ox, oy, oz );
	return slot;
}

// Box3D's own allocator (core.c), which b3DestroyMesh and b3DestroyHeightField free with: an imported block must come
// from it, with its alignment and its byte count.
extern void* b3Alloc( size_t size );

/// Where a mesh or height field description's data starts in this instance's memory, or 0 for any other description.
/// Box3D keeps either as one block addressed by offsets from its start, with no pointer in it, so the block's bytes
/// (bx_ShapeDesc_GetGeometryByteCount of them) can be copied out and made into a shape in another instance of the same
/// build: a worker's instance with no world builds the geometry, and the simulation's instance only copies it in.
BX_EXPORT const void* bx_ShapeDesc_GetGeometryBytes( int slot )
{
	bxShapeDesc* desc = bxGetDesc( slot );
	if ( desc == NULL )
	{
		return NULL;
	}
	if ( desc->kind == bx_meshDesc )
	{
		return desc->mesh;
	}
	if ( desc->kind == bx_heightFieldDesc )
	{
		return desc->heightField;
	}
	return NULL;
}

/// The byte count of the block bx_ShapeDesc_GetGeometryBytes points at, or 0.
BX_EXPORT int bx_ShapeDesc_GetGeometryByteCount( int slot )
{
	bxShapeDesc* desc = bxGetDesc( slot );
	if ( desc == NULL )
	{
		return 0;
	}
	if ( desc->kind == bx_meshDesc && desc->mesh != NULL )
	{
		return desc->mesh->byteCount;
	}
	if ( desc->kind == bx_heightFieldDesc && desc->heightField != NULL )
	{
		return desc->heightField->byteCount;
	}
	return 0;
}

// Whether an array of count elements of size bytes at offset lies inside a block of byteCount bytes. An offset of 0
// means the array is absent.
static int bxInBlock( int32_t offset, int32_t count, int size, int byteCount )
{
	if ( offset == 0 )
	{
		return 1;
	}
	return offset > 0 && count >= 0 && (int64_t)offset + (int64_t)count * size <= byteCount;
}

/// A copy of bytes the caller has put in this instance's memory, in a block from Box3D's allocator, if they are a mesh
/// (kind 3) or height field (kind 4) block of this build, whole and with every array inside it. NULL otherwise.
static void* bxImportGeometry( const void* bytes, int byteCount, int kind )
{
	if ( bytes == NULL || byteCount < 16 )
	{
		return NULL;
	}
	if ( kind == bx_meshDesc )
	{
		if ( byteCount < (int)sizeof( b3MeshData ) )
		{
			return NULL;
		}
		b3MeshData header;
		memcpy( &header, bytes, sizeof( header ) );
		if ( header.version != B3_MESH_VERSION || header.byteCount != byteCount ||
			 bxInBlock( header.nodeOffset, header.nodeCount, (int)sizeof( b3MeshNode ), byteCount ) == 0 ||
			 bxInBlock( header.vertexOffset, header.vertexCount, (int)sizeof( b3Vec3 ), byteCount ) == 0 ||
			 bxInBlock( header.triangleOffset, header.triangleCount, (int)sizeof( b3MeshTriangle ), byteCount ) == 0 ||
			 bxInBlock( header.materialOffset, header.triangleCount, 1, byteCount ) == 0 ||
			 bxInBlock( header.flagsOffset, header.triangleCount, 1, byteCount ) == 0 )
		{
			return NULL;
		}
	}
	else
	{
		if ( byteCount < (int)sizeof( b3HeightFieldData ) )
		{
			return NULL;
		}
		b3HeightFieldData header;
		memcpy( &header, bytes, sizeof( header ) );
		int points = header.columnCount * header.rowCount;
		int cells = ( header.columnCount - 1 ) * ( header.rowCount - 1 );
		if ( header.version != B3_HEIGHT_FIELD_VERSION || header.byteCount != byteCount || header.columnCount < 2 ||
			 header.rowCount < 2 || bxInBlock( header.heightsOffset, points, 2, byteCount ) == 0 ||
			 bxInBlock( header.materialOffset, cells, 1, byteCount ) == 0 ||
			 bxInBlock( header.flagsOffset, 2 * cells, 1, byteCount ) == 0 )
		{
			return NULL;
		}
	}
	void* block = b3Alloc( (size_t)byteCount );
	if ( block != NULL )
	{
		memcpy( block, bytes, (size_t)byteCount );
	}
	return block;
}

/// A mesh description from the bytes of a mesh block (bx_ShapeDesc_GetGeometryBytes, from this instance or another of
/// the same build) that the caller has put at `bytes`: the block is copied as it is, and nothing in it needs fixing up.
/// The scale is the description's, as bx_ShapeDesc_CreateMesh takes it. Returns 0 if the bytes are not such a block.
BX_EXPORT int bx_ShapeDesc_CreateMeshFromBytes( const void* bytes, int byteCount, float sx, float sy, float sz )
{
	b3MeshData* mesh = (b3MeshData*)bxImportGeometry( bytes, byteCount, bx_meshDesc );
	if ( mesh == NULL )
	{
		return 0;
	}
	int slot = bxNewDesc( bx_meshDesc );
	s_descs[slot].mesh = mesh;
	s_descs[slot].meshScale = bxVec3( sx, sy, sz );
	return slot;
}

/// A height field description from the bytes of a height field block, as bx_ShapeDesc_CreateMeshFromBytes makes a mesh.
/// The block carries its scale, quantization and winding; (ox, oy, oz) is the description's local offset, as
/// bx_ShapeDesc_CreateHeightField takes it.
BX_EXPORT int bx_ShapeDesc_CreateHeightFieldFromBytes( const void* bytes, int byteCount, float ox, float oy, float oz )
{
	b3HeightFieldData* hf = (b3HeightFieldData*)bxImportGeometry( bytes, byteCount, bx_heightFieldDesc );
	if ( hf == NULL )
	{
		return 0;
	}
	int slot = bxNewDesc( bx_heightFieldDesc );
	s_descs[slot].heightField = hf;
	s_descs[slot].offset = bxVec3( ox, oy, oz );
	return slot;
}

BX_EXPORT int bx_ShapeDesc_CreateContainer( void )
{
	return bxNewDesc( bx_containerDesc );
}

BX_EXPORT void bx_ShapeDesc_AddChild( int parentSlot, int childSlot, float px, float py, float pz, float qx, float qy, float qz,
									  float qw, float sx, float sy, float sz )
{
	bxShapeDesc* parent = bxGetDesc( parentSlot );
	bxShapeDesc* child = bxGetDesc( childSlot );
	if ( parent == NULL || child == NULL || parent->kind != bx_containerDesc || parentSlot == childSlot )
	{
		return;
	}
	if ( parent->childCount >= parent->childCapacity )
	{
		int capacity = parent->childCapacity == 0 ? 4 : parent->childCapacity * 2;
		parent->children = (bxChild*)realloc( parent->children, (size_t)capacity * sizeof( bxChild ) );
		parent->childCapacity = capacity;
	}
	bxChild* c = parent->children + parent->childCount;
	c->desc = childSlot;
	c->transform = bxTransform( px, py, pz, qx, qy, qz, qw );
	c->scale = bxVec3( sx, sy, sz );
	parent->childCount += 1;
}

BX_EXPORT void bx_ShapeDesc_RemoveChild( int parentSlot, int index )
{
	bxShapeDesc* parent = bxGetDesc( parentSlot );
	if ( parent == NULL || index < 0 || index >= parent->childCount )
	{
		return;
	}
	memmove( parent->children + index, parent->children + index + 1, (size_t)( parent->childCount - index - 1 ) * sizeof( bxChild ) );
	parent->childCount -= 1;
}

BX_EXPORT int bx_ShapeDesc_GetChildCount( int slot )
{
	bxShapeDesc* desc = bxGetDesc( slot );
	return desc == NULL ? 0 : desc->childCount;
}

BX_EXPORT int bx_ShapeDesc_GetKind( int slot )
{
	bxShapeDesc* desc = bxGetDesc( slot );
	return desc == NULL ? -1 : desc->kind;
}

BX_EXPORT void bx_ShapeDesc_SetMaterial( int slot, float friction, float restitution )
{
	bxShapeDesc* desc = bxGetDesc( slot );
	if ( desc != NULL )
	{
		desc->friction = friction;
		desc->restitution = restitution;
	}
}

BX_EXPORT float bx_ShapeDesc_GetFriction( int slot )
{
	bxShapeDesc* desc = bxGetDesc( slot );
	return desc == NULL ? 0.0f : desc->friction;
}

BX_EXPORT float bx_ShapeDesc_GetRestitution( int slot )
{
	bxShapeDesc* desc = bxGetDesc( slot );
	return desc == NULL ? 0.0f : desc->restitution;
}

BX_EXPORT void bx_ShapeDesc_SetDensity( int slot, float density )
{
	bxShapeDesc* desc = bxGetDesc( slot );
	if ( desc != NULL )
	{
		desc->density = density;
	}
}

BX_EXPORT float bx_ShapeDesc_GetDensity( int slot )
{
	bxShapeDesc* desc = bxGetDesc( slot );
	return desc == NULL ? 0.0f : desc->density;
}

BX_EXPORT void bx_ShapeDesc_SetFilter( int slot, unsigned int categoryBits, unsigned int maskBits )
{
	bxShapeDesc* desc = bxGetDesc( slot );
	if ( desc != NULL )
	{
		desc->categoryBits = (uint64_t)categoryBits;
		desc->maskBits = (uint64_t)maskBits;
	}
}

BX_EXPORT unsigned int bx_ShapeDesc_GetCategoryBits( int slot )
{
	bxShapeDesc* desc = bxGetDesc( slot );
	return desc == NULL ? 0u : (unsigned int)( desc->categoryBits & 0xFFFFFFFFull );
}

BX_EXPORT unsigned int bx_ShapeDesc_GetMaskBits( int slot )
{
	bxShapeDesc* desc = bxGetDesc( slot );
	return desc == NULL ? 0u : (unsigned int)( desc->maskBits & 0xFFFFFFFFull );
}

/// Box2D style collision group: shapes sharing a negative group never collide, a positive group always collides.
BX_EXPORT void bx_ShapeDesc_SetGroup( int slot, int groupIndex )
{
	bxShapeDesc* desc = bxGetDesc( slot );
	if ( desc != NULL )
	{
		desc->groupIndex = groupIndex;
	}
}

BX_EXPORT void bx_ShapeDesc_SetRollingResistance( int slot, float value )
{
	bxShapeDesc* desc = bxGetDesc( slot );
	if ( desc != NULL )
	{
		desc->rollingResistance = value;
	}
}

BX_EXPORT void bx_ShapeDesc_SetSensor( int slot, int flag )
{
	bxShapeDesc* desc = bxGetDesc( slot );
	if ( desc != NULL )
	{
		desc->isSensor = flag != 0;
	}
}

BX_EXPORT int bx_ShapeDesc_IsSensor( int slot )
{
	bxShapeDesc* desc = bxGetDesc( slot );
	return desc == NULL ? 0 : desc->isSensor;
}

/// Whether a static shape made from this description looks for its own pairs on the next step (1, Box3D's default), or
/// waits until a moving shape finds it (0). With 0 a static never enters the broad phase's move buffer, which saves the
/// step the pair slots it would reserve for it (Box3D keeps its step stack at 1.5 times the largest it has needed), and
/// a static made where a moving shape's fat bounds already reach it is paired only once that shape moves again, so a
/// static made late pairs on the same step as one made at the start. Off on a container, it is off for every shape made
/// from its children. Dynamic and kinematic shapes always look for pairs.
BX_EXPORT void bx_ShapeDesc_SetInvokeContactCreation( int slot, int flag )
{
	bxShapeDesc* desc = bxGetDesc( slot );
	if ( desc != NULL )
	{
		desc->invokeContactCreation = flag != 0;
	}
}

BX_EXPORT int bx_ShapeDesc_GetInvokeContactCreation( int slot )
{
	bxShapeDesc* desc = bxGetDesc( slot );
	return desc == NULL ? 0 : desc->invokeContactCreation;
}

static b3AABB bxDescAABB( bxShapeDesc* desc, b3Transform xf, b3Vec3 scale, int depth )
{
	b3AABB aabb = { b3Vec3_zero, b3Vec3_zero };
	switch ( desc->kind )
	{
		case bx_sphereDesc:
		{
			b3Sphere s = desc->sphere;
			s.center = bxMulScale( s.center, scale );
			s.radius *= bxMaxAbsScale( scale );
			return b3ComputeSphereAABB( &s, xf );
		}
		case bx_capsuleDesc:
		{
			b3Capsule c = desc->capsule;
			c.center1 = bxMulScale( c.center1, scale );
			c.center2 = bxMulScale( c.center2, scale );
			c.radius *= bxMaxAbsScale( scale );
			return b3ComputeCapsuleAABB( &c, xf );
		}
		case bx_hullDesc:
		{
			b3AABB local = b3ComputeHullAABB( desc->hull, b3Transform_identity );
			b3Vec3 lo = bxMulScale( local.lowerBound, scale );
			b3Vec3 hi = bxMulScale( local.upperBound, scale );
			b3AABB scaled = { b3Min( lo, hi ), b3Max( lo, hi ) };
			// conservative: rotate the 8 corners
			b3Vec3 minP = { FLT_MAX, FLT_MAX, FLT_MAX };
			b3Vec3 maxP = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
			for ( int i = 0; i < 8; ++i )
			{
				b3Vec3 corner = { ( i & 1 ) ? scaled.upperBound.x : scaled.lowerBound.x, ( i & 2 ) ? scaled.upperBound.y : scaled.lowerBound.y,
								  ( i & 4 ) ? scaled.upperBound.z : scaled.lowerBound.z };
				b3Vec3 p = b3Add( xf.p, b3RotateVector( xf.q, corner ) );
				minP = b3Min( minP, p );
				maxP = b3Max( maxP, p );
			}
			aabb.lowerBound = minP;
			aabb.upperBound = maxP;
			return aabb;
		}
		case bx_meshDesc:
			return b3ComputeMeshAABB( desc->mesh, xf, bxMulScale( desc->meshScale, scale ) );
		case bx_heightFieldDesc:
		{
			b3Transform offset = { desc->offset, b3Quat_identity };
			return b3ComputeHeightFieldAABB( desc->heightField, b3MulTransforms( xf, offset ) );
		}
		case bx_containerDesc:
		{
			int first = 1;
			if ( depth > 8 )
			{
				return aabb;
			}
			for ( int i = 0; i < desc->childCount; ++i )
			{
				bxShapeDesc* child = bxGetDesc( desc->children[i].desc );
				if ( child == NULL )
				{
					continue;
				}
				b3Transform childXf = b3MulTransforms( xf, desc->children[i].transform );
				b3AABB childBox = bxDescAABB( child, childXf, bxMulScale( scale, desc->children[i].scale ), depth + 1 );
				aabb = first ? childBox : b3AABB_Union( aabb, childBox );
				first = 0;
			}
			return aabb;
		}
		default:
			return aabb;
	}
}

/// scratch: [minx, miny, minz, maxx, maxy, maxz]
BX_EXPORT void bx_ShapeDesc_GetAABB( int slot )
{
	bxShapeDesc* desc = bxGetDesc( slot );
	memset( s_scratch, 0, 6 * sizeof( float ) );
	if ( desc == NULL )
	{
		return;
	}
	b3AABB aabb = bxDescAABB( desc, b3Transform_identity, b3Vec3_one, 0 );
	bxWriteVec3( 0, aabb.lowerBound );
	bxWriteVec3( 3, aabb.upperBound );
}

static void bxFreeDescGeometry( bxShapeDesc* desc )
{
	if ( desc->hull != NULL )
	{
		b3DestroyHull( desc->hull );
		desc->hull = NULL;
	}
	if ( desc->mesh != NULL )
	{
		b3DestroyMesh( desc->mesh );
		desc->mesh = NULL;
	}
	if ( desc->heightField != NULL )
	{
		b3DestroyHeightField( desc->heightField );
		desc->heightField = NULL;
	}
}

BX_EXPORT void bx_ShapeDesc_Destroy( int slot )
{
	bxShapeDesc* desc = bxGetDesc( slot );
	if ( desc == NULL )
	{
		return;
	}
	free( desc->children );
	desc->children = NULL;
	desc->childCount = 0;
	desc->childCapacity = 0;
	desc->alive = 0;
	// hull data is copied into the world database so it is always safe to free.
	// mesh and height field data are referenced by live shapes, keep them until the last one goes.
	if ( desc->refCount <= 0 )
	{
		bxFreeDescGeometry( desc );
		memset( desc, 0, sizeof( bxShapeDesc ) );
		s_freeDescs[s_freeDescCount++] = slot;
	}
	else if ( desc->hull != NULL )
	{
		b3DestroyHull( desc->hull );
		desc->hull = NULL;
	}
}

static void bxDescRelease( int slot )
{
	if ( slot <= 0 || slot >= s_descCount )
	{
		return;
	}
	bxShapeDesc* desc = s_descs + slot;
	if ( desc->kind != bx_meshDesc && desc->kind != bx_heightFieldDesc )
	{
		return;
	}
	desc->refCount -= 1;
	if ( desc->alive == 0 && desc->refCount <= 0 )
	{
		bxFreeDescGeometry( desc );
		memset( desc, 0, sizeof( bxShapeDesc ) );
		s_freeDescs[s_freeDescCount++] = slot;
	}
}

// ---------------------------------------------------------------------------------------------
// Shape instantiation on bodies
// ---------------------------------------------------------------------------------------------

// Counts every box3d shape the shim has created. Rebuilding a shape description on its bodies is the expensive path,
// so this makes it observable (bx_GetShapeBuildCount).
static int s_shapeBuildCount;

BX_EXPORT int bx_GetShapeBuildCount( void )
{
	return s_shapeBuildCount;
}

/// Live shape descriptions, including the mesh copies baked for container children. Used to spot leaks.
BX_EXPORT int bx_GetShapeDescCount( void )
{
	int count = 0;
	for ( int i = 1; i < s_descCount; ++i )
	{
		if ( s_descs[i].alive != 0 || s_descs[i].refCount > 0 )
		{
			count += 1;
		}
	}
	return count;
}

/// descSlot is the description the shape belongs to, geomSlot the one owning the geometry it was built from (the same,
/// unless a transformed mesh copy was baked for this body).
static void bxBodyPushShape( bxBody* body, b3ShapeId shapeId, int descSlot, int geomSlot )
{
	if ( B3_IS_NULL( shapeId ) )
	{
		return;
	}
	s_shapeBuildCount += 1;
	if ( body->shapeCount >= body->shapeCapacity )
	{
		int capacity = body->shapeCapacity == 0 ? 4 : body->shapeCapacity * 2;
		body->shapes = (b3ShapeId*)realloc( body->shapes, (size_t)capacity * sizeof( b3ShapeId ) );
		body->shapeDescs = (int*)realloc( body->shapeDescs, (size_t)capacity * sizeof( int ) );
		body->geomDescs = (int*)realloc( body->geomDescs, (size_t)capacity * sizeof( int ) );
		body->shapeCapacity = capacity;
	}
	b3Shape_SetUserData( shapeId, (void*)(intptr_t)descSlot );
	body->shapes[body->shapeCount] = shapeId;
	body->shapeDescs[body->shapeCount] = descSlot;
	body->geomDescs[body->shapeCount] = geomSlot;
	body->shapeCount += 1;
	if ( body->clipEnabled )
	{
		b3Shape_EnablePreSolveEvents( shapeId, true );
	}
	bxShapeDesc* geom = bxGetDesc( geomSlot );
	if ( geom != NULL && ( geom->kind == bx_meshDesc || geom->kind == bx_heightFieldDesc ) )
	{
		geom->refCount += 1;
	}
}

/// Box3D mesh shapes have no local transform, so a mesh inside a container is baked into a private transformed copy of
/// the mesh data. Returns a new description owning that copy, or 0.
static int bxBakeTransformedMesh( const bxShapeDesc* source, b3Transform xf, b3Vec3 scale )
{
	const b3Vec3* vertices = b3GetMeshVertices( source->mesh );
	const b3MeshTriangle* triangles = b3GetMeshTriangles( source->mesh );
	int vertexCount = source->mesh->vertexCount;
	int triangleCount = source->mesh->triangleCount;
	if ( vertices == NULL || triangles == NULL || vertexCount < 3 || triangleCount < 1 )
	{
		return 0;
	}
	b3Vec3* baked = (b3Vec3*)malloc( (size_t)vertexCount * sizeof( b3Vec3 ) );
	int32_t* indices = (int32_t*)malloc( (size_t)triangleCount * 3 * sizeof( int32_t ) );
	if ( baked == NULL || indices == NULL )
	{
		free( baked );
		free( indices );
		return 0;
	}
	for ( int i = 0; i < vertexCount; ++i )
	{
		baked[i] = b3Add( xf.p, b3RotateVector( xf.q, bxMulScale( vertices[i], scale ) ) );
	}
	// a mirroring scale flips the winding, so swap two indices to keep the triangles facing outwards
	int mirrored = scale.x * scale.y * scale.z < 0.0f;
	for ( int i = 0; i < triangleCount; ++i )
	{
		indices[3 * i + 0] = triangles[i].index1;
		indices[3 * i + 1] = mirrored ? triangles[i].index3 : triangles[i].index2;
		indices[3 * i + 2] = mirrored ? triangles[i].index2 : triangles[i].index3;
	}
	b3MeshDef def = { 0 };
	def.vertices = baked;
	def.vertexCount = vertexCount;
	def.indices = indices;
	def.triangleCount = triangleCount;
	def.identifyEdges = true;
	b3MeshData* mesh = b3CreateMesh( &def, NULL, 0 );
	free( baked );
	free( indices );
	if ( mesh == NULL )
	{
		return 0;
	}
	int slot = bxNewDesc( bx_meshDesc );
	s_descs[slot].mesh = mesh;
	return slot;
}

/// invoke is 0 when a container above this description has contact creation off.
static void bxInstantiate( bxBody* body, int descSlot, b3Transform xf, b3Vec3 scale, int depth, int invoke )
{
	bxShapeDesc* desc = bxGetDesc( descSlot );
	if ( desc == NULL || depth > 8 )
	{
		return;
	}
	invoke = invoke != 0 && desc->invokeContactCreation != 0;

	b3ShapeDef def = b3DefaultShapeDef();
	def.density = desc->density;
	def.baseMaterial.friction = desc->friction;
	def.baseMaterial.restitution = desc->restitution;
	def.filter.categoryBits = desc->categoryBits;
	def.filter.maskBits = desc->maskBits;
	def.filter.groupIndex = desc->groupIndex;
	def.baseMaterial.rollingResistance = desc->rollingResistance;
	def.isSensor = desc->isSensor != 0;
	// Visitors must opt in to be seen by sensors. Babylon triggers see everything.
	def.enableSensorEvents = true;
	def.enableContactEvents = body->contactEvents != 0;
	def.enableHitEvents = body->hitEvents != 0;
	// the caller applies the mass once after instantiating every shape of the description
	def.updateBodyMass = false;
	def.invokeContactCreation = invoke != 0;
	// the shape takes the next index on the body, whichever Box3D body it is made on; a body without a key leaves its
	// shapes at zero, so they fall back to their ids as unkeyed shapes do
	def.featureKey = body->featureKey == 0 ? 0 : ( body->featureKey << BX_FEATURE_INDEX_BITS ) | (uint64_t)body->shapeCount;

	switch ( desc->kind )
	{
		case bx_sphereDesc:
		{
			b3Sphere s = desc->sphere;
			s.center = b3Add( xf.p, b3RotateVector( xf.q, bxMulScale( s.center, scale ) ) );
			s.radius *= bxMaxAbsScale( scale );
			bxBodyPushShape( body, b3CreateSphereShape( body->id, &def, &s ), descSlot, descSlot );
			break;
		}
		case bx_capsuleDesc:
		{
			b3Capsule c = desc->capsule;
			c.center1 = b3Add( xf.p, b3RotateVector( xf.q, bxMulScale( c.center1, scale ) ) );
			c.center2 = b3Add( xf.p, b3RotateVector( xf.q, bxMulScale( c.center2, scale ) ) );
			c.radius *= bxMaxAbsScale( scale );
			bxBodyPushShape( body, b3CreateCapsuleShape( body->id, &def, &c ), descSlot, descSlot );
			break;
		}
		case bx_hullDesc:
		{
			if ( bxIsIdentity( xf, scale ) )
			{
				bxBodyPushShape( body, b3CreateHullShape( body->id, &def, desc->hull ), descSlot, descSlot );
			}
			else
			{
				bxBodyPushShape( body, b3CreateTransformedHullShape( body->id, &def, desc->hull, xf, scale ), descSlot, descSlot );
			}
			break;
		}
		case bx_meshDesc:
		{
			// Mesh shapes have no local transform in box3d, only a scale. A mesh that sits inside a container with an
			// offset or a rotation gets a transformed copy of its data baked for this body.
			b3Vec3 meshScale = bxMulScale( desc->meshScale, scale );
			if ( bxIsIdentity( xf, b3Vec3_one ) )
			{
				bxBodyPushShape( body, b3CreateMeshShape( body->id, &def, desc->mesh, meshScale ), descSlot, descSlot );
			}
			else
			{
				int baked = bxBakeTransformedMesh( desc, xf, meshScale );
				if ( baked != 0 )
				{
					b3ShapeId shapeId = b3CreateMeshShape( body->id, &def, s_descs[baked].mesh, b3Vec3_one );
					if ( B3_IS_NON_NULL( shapeId ) )
					{
						bxBodyPushShape( body, shapeId, descSlot, baked );
					}
					else
					{
						// nothing recorded the baked copy, so free it here instead of leaking the slot and its mesh
						bx_ShapeDesc_Destroy( baked );
					}
				}
			}
			break;
		}
		case bx_heightFieldDesc:
		{
			b3Transform offset = { desc->offset, b3Quat_identity };
			b3Transform local = b3MulTransforms( xf, offset );
			if ( bxIsIdentity( local, b3Vec3_one ) )
			{
				bxBodyPushShape( body, b3CreateHeightFieldShape( body->id, &def, desc->heightField ), descSlot, descSlot );
			}
			else
			{
				if ( body->helperCount >= body->helperCapacity )
				{
					int capacity = body->helperCapacity == 0 ? 2 : body->helperCapacity * 2;
					body->helpers = (bxHelper*)realloc( body->helpers, (size_t)capacity * sizeof( bxHelper ) );
					body->helperCapacity = capacity;
				}
				b3WorldTransform bodyXf = b3Body_GetTransform( body->id );
				b3WorldTransform world = b3MulWorldTransforms( bodyXf, local );
				b3BodyDef helperDef = b3DefaultBodyDef();
				helperDef.type = b3_staticBody;
				helperDef.position = world.p;
				helperDef.rotation = world.q;
				helperDef.userData = (void*)(intptr_t)( body - s_bodies );
				b3BodyId helperId = b3CreateBody( b3Body_GetWorld( body->id ), &helperDef );
				body->helpers[body->helperCount].id = helperId;
				body->helpers[body->helperCount].local = local;
				body->helperCount += 1;
				bxBodyPushShape( body, b3CreateHeightFieldShape( helperId, &def, desc->heightField ), descSlot, descSlot );
			}
			break;
		}
		case bx_containerDesc:
		{
			// Instantiating a child can bake a mesh, which allocates a description and may move the description table,
			// so `desc` must be re-fetched every iteration instead of being held across the recursion.
			for ( int i = 0;; ++i )
			{
				bxShapeDesc* container = bxGetDesc( descSlot );
				if ( container == NULL || i >= container->childCount )
				{
					break;
				}
				bxChild child = container->children[i];
				bxInstantiate( body, child.desc, b3MulTransforms( xf, child.transform ), bxMulScale( scale, child.scale ), depth + 1,
							   invoke );
			}
			break;
		}
		default:
			break;
	}
}

/// Replace all shapes on the body with an instantiation of the shape description (0 removes all shapes).
BX_EXPORT void bx_Body_SetShape( int slot, int descSlot )
{
	BX_BODY( slot );
	bxReleaseBodyShapes( body, 1 );
	body->shapeDesc = descSlot;
	if ( descSlot != 0 )
	{
		bxInstantiate( body, descSlot, b3Transform_identity, b3Vec3_one, 0, 1 );
	}
	b3Body_ApplyMassFromShapes( body->id );
	bxPlaceMotionLock( body );
}

// ---------------------------------------------------------------------------------------------
// Per-shape handles: change one of a body's shapes without rebuilding the others. Changing a shape resets only its own
// contacts, where bx_Body_SetShape drops every contact the body has. A shape keeps its index for the body's lifetime,
// removed or not, so indices in contacts, events and ray hits stay valid. None of these changes the body's mass.
// ---------------------------------------------------------------------------------------------

static b3ShapeId bxBodyShape( int slot, int index )
{
	bxBody* body = bxGetBody( slot );
	if ( body == NULL || index < 0 || index >= body->shapeCount || b3Shape_IsValid( body->shapes[index] ) == false )
	{
		return b3_nullShapeId;
	}
	return body->shapes[index];
}

/// Replaces shape `index` with the hull of the points, given in the body's frame. Returns 1, or 0 when there is no such
/// shape or the points make no hull.
BX_EXPORT int bx_Body_SetShapeHull( int slot, int index, const float* points, int pointCount )
{
	b3ShapeId shapeId = bxBodyShape( slot, index );
	if ( B3_IS_NULL( shapeId ) )
	{
		return 0;
	}
	b3HullData* hull = bxCreateHull( points, pointCount );
	if ( hull == NULL )
	{
		return 0;
	}
	// the world keeps its own copy
	b3Shape_SetHull( shapeId, hull );
	b3DestroyHull( hull );
	return 1;
}

/// Moves shape `index` by (dx, dy, dz) in the body's frame. Works on hulls, spheres and capsules.
BX_EXPORT int bx_Body_TranslateShape( int slot, int index, float dx, float dy, float dz )
{
	b3ShapeId shapeId = bxBodyShape( slot, index );
	if ( B3_IS_NULL( shapeId ) )
	{
		return 0;
	}
	b3Vec3 offset = bxVec3( dx, dy, dz );
	switch ( b3Shape_GetType( shapeId ) )
	{
		case b3_hullShape:
		{
			b3Transform xf = { offset, b3Quat_identity };
			b3HullData* moved = b3CloneAndTransformHull( b3Shape_GetHull( shapeId ), xf, b3Vec3_one );
			if ( moved == NULL )
			{
				return 0;
			}
			b3Shape_SetHull( shapeId, moved );
			b3DestroyHull( moved );
			return 1;
		}
		case b3_sphereShape:
		{
			b3Sphere sphere = b3Shape_GetSphere( shapeId );
			sphere.center = b3Add( sphere.center, offset );
			b3Shape_SetSphere( shapeId, &sphere );
			return 1;
		}
		case b3_capsuleShape:
		{
			b3Capsule capsule = b3Shape_GetCapsule( shapeId );
			capsule.center1 = b3Add( capsule.center1, offset );
			capsule.center2 = b3Add( capsule.center2, offset );
			b3Shape_SetCapsule( shapeId, &capsule );
			return 1;
		}
		default:
			return 0;
	}
}

/// Sets shape `index`'s collision filter. Its contacts are re-found on the next step.
BX_EXPORT void bx_Body_SetShapeFilter( int slot, int index, unsigned int categoryBits, unsigned int maskBits, int groupIndex )
{
	b3ShapeId shapeId = bxBodyShape( slot, index );
	if ( B3_IS_NULL( shapeId ) )
	{
		return;
	}
	b3Filter filter = b3Shape_GetFilter( shapeId );
	filter.categoryBits = (uint64_t)categoryBits;
	filter.maskBits = (uint64_t)maskBits;
	filter.groupIndex = groupIndex;
	b3Shape_SetFilter( shapeId, filter, true );
}

/// Removes shape `index` from the body. The other shapes keep their indices, and this one stays empty.
BX_EXPORT void bx_Body_RemoveShape( int slot, int index )
{
	b3ShapeId shapeId = bxBodyShape( slot, index );
	if ( B3_IS_NULL( shapeId ) )
	{
		return;
	}
	bxBody* body = bxGetBody( slot );
	b3DestroyShape( shapeId, false );
	int geomSlot = body->geomDescs[index];
	if ( geomSlot != body->shapeDescs[index] )
	{
		// a mesh baked for this body alone, nothing else refers to it
		bx_ShapeDesc_Destroy( geomSlot );
	}
	bxDescRelease( geomSlot );
	body->shapes[index] = b3_nullShapeId;
	body->shapeDescs[index] = 0;
	body->geomDescs[index] = 0;
}

/// Is there a shape at `index`? 0 once it has been removed.
BX_EXPORT int bx_Body_HasShape( int slot, int index )
{
	return B3_IS_NON_NULL( bxBodyShape( slot, index ) ) ? 1 : 0;
}

/// scratch: [kind (0 sphere, 1 capsule, 2 hull, else -1), vertexCount, aabb min xyz, aabb max xyz] of shape `index`,
/// its bounds in the body's frame, so a test or the sim can see where a changed shape now is.
BX_EXPORT void bx_Body_GetShapeInfo( int slot, int index )
{
	memset( s_scratch, 0, 8 * sizeof( float ) );
	s_scratch[0] = -1.0f;
	b3ShapeId shapeId = bxBodyShape( slot, index );
	if ( B3_IS_NULL( shapeId ) )
	{
		return;
	}
	b3AABB box = { { FLT_MAX, FLT_MAX, FLT_MAX }, { -FLT_MAX, -FLT_MAX, -FLT_MAX } };
	switch ( b3Shape_GetType( shapeId ) )
	{
		case b3_sphereShape:
		{
			b3Sphere s = b3Shape_GetSphere( shapeId );
			b3Vec3 r = { s.radius, s.radius, s.radius };
			box = (b3AABB){ b3Sub( s.center, r ), b3Add( s.center, r ) };
			s_scratch[0] = 0.0f;
			break;
		}
		case b3_capsuleShape:
		{
			b3Capsule c = b3Shape_GetCapsule( shapeId );
			b3Vec3 r = { c.radius, c.radius, c.radius };
			box = (b3AABB){ b3Sub( b3Min( c.center1, c.center2 ), r ), b3Add( b3Max( c.center1, c.center2 ), r ) };
			s_scratch[0] = 1.0f;
			break;
		}
		case b3_hullShape:
		{
			const b3HullData* hull = b3Shape_GetHull( shapeId );
			const b3Vec3* points = b3GetHullPoints( hull );
			for ( int i = 0; i < hull->vertexCount; ++i )
			{
				box.lowerBound = b3Min( box.lowerBound, points[i] );
				box.upperBound = b3Max( box.upperBound, points[i] );
			}
			s_scratch[0] = 2.0f;
			s_scratch[1] = (float)hull->vertexCount;
			break;
		}
		default:
			return;
	}
	bxWriteVec3( 2, box.lowerBound );
	bxWriteVec3( 5, box.upperBound );
}

/// Properties that can be changed on live shapes, see bx_Body_SyncShapeDesc.
typedef enum bxSyncFlags
{
	bx_syncFilter = 1,
	bx_syncMaterial = 2,
	bx_syncDensity = 4,
} bxSyncFlags;

/// Applies changed description properties to the shapes this body already has, instead of rebuilding them. Rebuilding
/// loses contacts and re-applies the mass, and Babylon games change filters on live jointed bodies often.
BX_EXPORT void bx_Body_SyncShapeDesc( int slot, int descSlot, int what )
{
	BX_BODY( slot );
	bxShapeDesc* desc = bxGetDesc( descSlot );
	if ( desc == NULL )
	{
		return;
	}
	int massChanged = 0;
	for ( int i = 0; i < body->shapeCount; ++i )
	{
		if ( body->shapeDescs[i] != descSlot || b3Shape_IsValid( body->shapes[i] ) == false )
		{
			continue;
		}
		b3ShapeId shapeId = body->shapes[i];
		if ( what & bx_syncFilter )
		{
			b3Filter filter = b3Shape_GetFilter( shapeId );
			filter.categoryBits = desc->categoryBits;
			filter.maskBits = desc->maskBits;
			filter.groupIndex = desc->groupIndex;
			// true: contacts that the new filter forbids are dropped and new pairs are found on the next step
			b3Shape_SetFilter( shapeId, filter, true );
		}
		if ( what & bx_syncMaterial )
		{
			b3SurfaceMaterial material = b3Shape_GetSurfaceMaterial( shapeId );
			material.friction = desc->friction;
			material.restitution = desc->restitution;
			material.rollingResistance = desc->rollingResistance;
			b3Shape_SetSurfaceMaterial( shapeId, material );
		}
		if ( what & bx_syncDensity )
		{
			b3Shape_SetDensity( shapeId, desc->density, false );
			massChanged = 1;
		}
	}
	if ( massChanged )
	{
		b3Body_ApplyMassFromShapes( body->id );
		bxPlaceMotionLock( body );
	}
}

BX_EXPORT int bx_Body_GetShapeDesc( int slot )
{
	BX_BODY_RET( slot, 0 );
	return body->shapeDesc;
}

// ---------------------------------------------------------------------------------------------
// Debug geometry (for the physics viewer)
// ---------------------------------------------------------------------------------------------

static bxFloatBuffer s_debugPositions;
static int* s_debugIndices;
static int s_debugIndexCount;
static int s_debugIndexCapacity;

static void bxDebugPushVertex( b3Vec3 p )
{
	bxFloatBuffer_Reserve( &s_debugPositions, s_debugPositions.count + 3 );
	s_debugPositions.data[s_debugPositions.count++] = p.x;
	s_debugPositions.data[s_debugPositions.count++] = p.y;
	s_debugPositions.data[s_debugPositions.count++] = p.z;
}

static void bxDebugPushTriangle( int a, int b, int c )
{
	if ( s_debugIndexCount + 3 > s_debugIndexCapacity )
	{
		int capacity = s_debugIndexCapacity == 0 ? 256 : s_debugIndexCapacity * 2;
		while ( capacity < s_debugIndexCount + 3 )
		{
			capacity *= 2;
		}
		s_debugIndices = (int*)realloc( s_debugIndices, (size_t)capacity * sizeof( int ) );
		s_debugIndexCapacity = capacity;
	}
	s_debugIndices[s_debugIndexCount++] = a;
	s_debugIndices[s_debugIndexCount++] = b;
	s_debugIndices[s_debugIndexCount++] = c;
}

static void bxDebugHull( const b3HullData* hull, b3Transform xf, b3Vec3 scale )
{
	const b3Vec3* points = b3GetHullPoints( hull );
	const b3HullHalfEdge* edges = b3GetHullEdges( hull );
	const b3HullFace* faces = b3GetHullFaces( hull );
	for ( int f = 0; f < hull->faceCount; ++f )
	{
		int startEdge = faces[f].edge;
		int base = s_debugPositions.count / 3;
		int count = 0;
		int e = startEdge;
		do
		{
			b3Vec3 p = points[edges[e].origin];
			bxDebugPushVertex( b3Add( xf.p, b3RotateVector( xf.q, bxMulScale( p, scale ) ) ) );
			count += 1;
			e = edges[e].next;
		} while ( e != startEdge && count < 256 );
		for ( int i = 1; i + 1 < count; ++i )
		{
			bxDebugPushTriangle( base, base + i, base + i + 1 );
		}
	}
}

static void bxDebugDesc( int descSlot, b3Transform xf, b3Vec3 scale, int depth )
{
	bxShapeDesc* desc = bxGetDesc( descSlot );
	if ( desc == NULL || depth > 8 )
	{
		return;
	}
	switch ( desc->kind )
	{
		case bx_hullDesc:
			bxDebugHull( desc->hull, xf, scale );
			break;
		case bx_meshDesc:
		{
			int base = s_debugPositions.count / 3;
			const b3Vec3* vertices = b3GetMeshVertices( desc->mesh );
			const b3MeshTriangle* triangles = b3GetMeshTriangles( desc->mesh );
			b3Vec3 fullScale = bxMulScale( desc->meshScale, scale );
			for ( int i = 0; i < desc->mesh->vertexCount; ++i )
			{
				bxDebugPushVertex( b3Add( xf.p, b3RotateVector( xf.q, bxMulScale( vertices[i], fullScale ) ) ) );
			}
			for ( int i = 0; i < desc->mesh->triangleCount; ++i )
			{
				bxDebugPushTriangle( base + triangles[i].index1, base + triangles[i].index2, base + triangles[i].index3 );
			}
			break;
		}
		case bx_containerDesc:
			for ( int i = 0; i < desc->childCount; ++i )
			{
				bxChild child = desc->children[i];
				bxDebugDesc( child.desc, b3MulTransforms( xf, child.transform ), bxMulScale( scale, child.scale ), depth + 1 );
			}
			break;
		default:
			// spheres, capsules and height fields are drawn by the plugin from their parameters
			break;
	}
}

/// Builds triangle geometry for hulls and meshes in the description. Returns the vertex count.
BX_EXPORT int bx_ShapeDesc_BuildDebugGeometry( int slot )
{
	s_debugPositions.count = 0;
	s_debugIndexCount = 0;
	bxDebugDesc( slot, b3Transform_identity, b3Vec3_one, 0 );
	return s_debugPositions.count / 3;
}

BX_EXPORT float* bx_DebugPositionsPtr( void )
{
	return s_debugPositions.data;
}

BX_EXPORT int* bx_DebugIndicesPtr( void )
{
	return s_debugIndices;
}

BX_EXPORT int bx_DebugIndexCount( void )
{
	return s_debugIndexCount;
}

// ---------------------------------------------------------------------------------------------
// Joints
// ---------------------------------------------------------------------------------------------

typedef enum bxJointType
{
	bx_weldJoint = 0,
	bx_sphericalJoint = 1,
	bx_revoluteJoint = 2,
	bx_prismaticJoint = 3,
	bx_distanceJoint = 4,
	bx_filterJoint = 5,
	bx_wheelJoint = 6,
	bx_parallelJoint = 7,
	bx_moverJoint = 8,
	bx_pogoJoint = 9,
	bx_tireJoint = 10,
} bxJointType;

/// Frames are read from scratch: [ax, ay, az, aqx, aqy, aqz, aqw, bx, by, bz, bqx, bqy, bqz, bqw]
/// Wheel joints read 16 more values from scratch[14..]: enableSuspension, suspensionHertz, suspensionDamping,
/// enableSuspensionLimit, lowerSuspension, upperSuspension, enableSpinMotor, maxSpinTorque, spinSpeed, enableSteering,
/// steeringHertz, steeringDamping, targetSteering, maxSteeringTorque, enableSteeringLimit, lowerSteering, upperSteering.
/// Parallel joints read [hertz, dampingRatio, maxTorque] from scratch[14..].
/// Mover joints read the linear velocity [vx, vy, vz] from scratch[14..] and take the max force as param.
/// Pogo joints read [nx, ny, nz, hertz, dampingRatio, restLength, maxTensionForce, maxCompressionForce, impulse,
/// velocity] from scratch[14..]: the unit ground normal, the spring, its force limits, and the warm start.
/// Tire joints, body A the ground and body B the vehicle with frame B at the wheel's mount, x the suspension's up and z the
/// axle, read [nx, ny, nz, radius, halfWidth, maxSuspensionLength, restLength, suspensionHertz, suspensionDampingRatio,
/// bumpDampingRatio, maxSuspensionForce, bumpStopHertz, bumpStopDampingRatio, lateralFriction, rollingFriction,
/// rollingResistance, brakeForce, tireForceHeight, suspensionImpulse, stopImpulse, lateralImpulse, rollingImpulse] from
/// scratch[14..]: the ground's unit normal, the tire, and the warm start from the joint it replaces.
/// Returns the joint slot, 0 on failure.
// Fills the shared part of a joint definition. The definition must come from its b3Default*JointDef function so every
// field not set here keeps Box3D's default. In particular the force and torque thresholds default to FLT_MAX: a zeroed
// definition sets them to 0, which makes Box3D compute reaction forces and emit a joint event for every awake joint
// on every step.
static void bxFillJointBase( b3JointDef* base, bxBody* bodyA, bxBody* bodyB, int collideConnected )
{
	base->bodyIdA = bodyA->id;
	base->bodyIdB = bodyB->id;
	base->localFrameA = bxTransform( s_scratch[0], s_scratch[1], s_scratch[2], s_scratch[3], s_scratch[4], s_scratch[5], s_scratch[6] );
	base->localFrameB = bxTransform( s_scratch[7], s_scratch[8], s_scratch[9], s_scratch[10], s_scratch[11], s_scratch[12], s_scratch[13] );
	base->collideConnected = collideConnected != 0;
}

BX_EXPORT int bx_CreateJoint( int w, int type, int bodyASlot, int bodyBSlot, int collideConnected, float param )
{
	b3WorldId worldId = bxGetWorld( w );
	bxBody* bodyA = bxGetBody( bodyASlot );
	bxBody* bodyB = bxGetBody( bodyBSlot );
	if ( B3_IS_NULL( worldId ) || bodyA == NULL || bodyB == NULL )
	{
		return 0;
	}

	b3JointId jointId = b3_nullJointId;
	switch ( type )
	{
		case bx_weldJoint:
		{
			b3WeldJointDef def = b3DefaultWeldJointDef();
			bxFillJointBase( &def.base, bodyA, bodyB, collideConnected );
			jointId = b3CreateWeldJoint( worldId, &def );
			break;
		}
		case bx_sphericalJoint:
		{
			b3SphericalJointDef def = b3DefaultSphericalJointDef();
			bxFillJointBase( &def.base, bodyA, bodyB, collideConnected );
			jointId = b3CreateSphericalJoint( worldId, &def );
			break;
		}
		case bx_revoluteJoint:
		{
			b3RevoluteJointDef def = b3DefaultRevoluteJointDef();
			bxFillJointBase( &def.base, bodyA, bodyB, collideConnected );
			jointId = b3CreateRevoluteJoint( worldId, &def );
			break;
		}
		case bx_prismaticJoint:
		{
			b3PrismaticJointDef def = b3DefaultPrismaticJointDef();
			bxFillJointBase( &def.base, bodyA, bodyB, collideConnected );
			jointId = b3CreatePrismaticJoint( worldId, &def );
			break;
		}
		case bx_distanceJoint:
		{
			b3DistanceJointDef def = b3DefaultDistanceJointDef();
			bxFillJointBase( &def.base, bodyA, bodyB, collideConnected );
			def.length = param;
			def.enableLimit = true;
			def.minLength = param;
			def.maxLength = param;
			jointId = b3CreateDistanceJoint( worldId, &def );
			break;
		}
		case bx_wheelJoint:
		{
			b3WheelJointDef def = b3DefaultWheelJointDef();
			bxFillJointBase( &def.base, bodyA, bodyB, collideConnected );
			const float* p = s_scratch + 14;
			def.enableSuspensionSpring = p[0] != 0.0f;
			def.suspensionHertz = p[1];
			def.suspensionDampingRatio = p[2];
			def.enableSuspensionLimit = p[3] != 0.0f;
			def.lowerSuspensionLimit = p[4];
			def.upperSuspensionLimit = p[5];
			def.enableSpinMotor = p[6] != 0.0f;
			def.maxSpinTorque = p[7];
			def.spinSpeed = p[8];
			def.enableSteering = p[9] != 0.0f;
			def.steeringHertz = p[10];
			def.steeringDampingRatio = p[11];
			def.targetSteeringAngle = p[12];
			def.maxSteeringTorque = p[13];
			def.enableSteeringLimit = p[14] != 0.0f;
			def.lowerSteeringLimit = p[15];
			def.upperSteeringLimit = p[16];
			jointId = b3CreateWheelJoint( worldId, &def );
			break;
		}
		case bx_parallelJoint:
		{
			b3ParallelJointDef def = b3DefaultParallelJointDef();
			bxFillJointBase( &def.base, bodyA, bodyB, collideConnected );
			def.hertz = s_scratch[14];
			def.dampingRatio = s_scratch[15];
			def.maxTorque = s_scratch[16];
			jointId = b3CreateParallelJoint( worldId, &def );
			break;
		}
		case bx_filterJoint:
		{
			b3FilterJointDef def = b3DefaultFilterJointDef();
			bxFillJointBase( &def.base, bodyA, bodyB, collideConnected );
			jointId = b3CreateFilterJoint( worldId, &def );
			break;
		}
		case bx_moverJoint:
		{
			b3MoverJointDef def = b3DefaultMoverJointDef();
			bxFillJointBase( &def.base, bodyA, bodyB, collideConnected );
			def.linearVelocity = bxVec3( s_scratch[14], s_scratch[15], s_scratch[16] );
			def.maxForce = param;
			jointId = b3CreateMoverJoint( worldId, &def );
			break;
		}
		case bx_pogoJoint:
		{
			b3PogoJointDef def = b3DefaultPogoJointDef();
			bxFillJointBase( &def.base, bodyA, bodyB, collideConnected );
			const float* p = s_scratch + 14;
			def.normal = b3Normalize( bxVec3( p[0], p[1], p[2] ) );
			def.hertz = p[3];
			def.dampingRatio = p[4];
			def.restLength = p[5];
			def.maxTensionForce = p[6];
			def.maxCompressionForce = p[7];
			def.impulse = p[8];
			def.velocity = p[9];
			jointId = b3CreatePogoJoint( worldId, &def );
			break;
		}
		case bx_tireJoint:
		{
			b3TireJointDef def = b3DefaultTireJointDef();
			bxFillJointBase( &def.base, bodyA, bodyB, collideConnected );
			const float* p = s_scratch + 14;
			def.normal = b3Normalize( bxVec3( p[0], p[1], p[2] ) );
			def.radius = p[3];
			def.halfWidth = p[4];
			def.maxSuspensionLength = p[5];
			def.restLength = p[6];
			def.suspensionHertz = p[7];
			def.suspensionDampingRatio = p[8];
			def.bumpDampingRatio = p[9];
			def.maxSuspensionForce = p[10];
			def.bumpStopHertz = p[11];
			def.bumpStopDampingRatio = p[12];
			def.lateralFriction = p[13];
			def.rollingFriction = p[14];
			def.rollingResistance = p[15];
			def.brakeForce = p[16];
			def.tireForceHeight = p[17];
			def.suspensionImpulse = p[18];
			def.stopImpulse = p[19];
			def.lateralImpulse = p[20];
			def.rollingImpulse = p[21];
			jointId = b3CreateTireJoint( worldId, &def );
			break;
		}
		default:
			return 0;
	}

	if ( B3_IS_NULL( jointId ) )
	{
		return 0;
	}
	int slot = bxAllocJoint();
	s_joints[slot].id = jointId;
	s_joints[slot].alive = 1;
	b3Joint_SetUserData( jointId, (void*)(intptr_t)slot );
	return slot;
}

BX_EXPORT void bx_DestroyJoint( int slot )
{
	if ( slot <= 0 || slot >= s_jointCount || s_joints[slot].alive == 0 )
	{
		return;
	}
	if ( b3Joint_IsValid( s_joints[slot].id ) )
	{
		b3DestroyJoint( s_joints[slot].id, true );
	}
	memset( s_joints + slot, 0, sizeof( bxJoint ) );
	s_freeJoints[s_freeJointCount++] = slot;
}

BX_EXPORT int bx_Joint_IsValid( int slot )
{
	return B3_IS_NON_NULL( bxGetJointId( slot ) ) ? 1 : 0;
}

BX_EXPORT void bx_Joint_SetCollideConnected( int slot, int flag )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NON_NULL( id ) )
	{
		b3Joint_SetCollideConnected( id, flag != 0 );
	}
}

BX_EXPORT void bx_Joint_SetConstraintTuning( int slot, float hertz, float dampingRatio )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NON_NULL( id ) )
	{
		b3Joint_SetConstraintTuning( id, hertz, dampingRatio );
	}
}

BX_EXPORT void bx_Joint_WakeBodies( int slot )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NON_NULL( id ) )
	{
		b3Joint_WakeBodies( id );
	}
}

/// Enable or disable the primary limit of the joint (angle, translation, length, cone).
BX_EXPORT void bx_Joint_EnableLimit( int slot, int flag )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NULL( id ) )
	{
		return;
	}
	switch ( b3Joint_GetType( id ) )
	{
		case b3_revoluteJoint:
			b3RevoluteJoint_EnableLimit( id, flag != 0 );
			break;
		case b3_prismaticJoint:
			b3PrismaticJoint_EnableLimit( id, flag != 0 );
			break;
		case b3_distanceJoint:
			b3DistanceJoint_EnableLimit( id, flag != 0 );
			break;
		case b3_sphericalJoint:
			b3SphericalJoint_EnableConeLimit( id, flag != 0 );
			break;
		default:
			break;
	}
}

BX_EXPORT void bx_Joint_SetLimits( int slot, float lower, float upper )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NULL( id ) )
	{
		return;
	}
	switch ( b3Joint_GetType( id ) )
	{
		case b3_revoluteJoint:
			b3RevoluteJoint_SetLimits( id, lower, upper );
			break;
		case b3_prismaticJoint:
			b3PrismaticJoint_SetLimits( id, lower, upper );
			break;
		case b3_distanceJoint:
			b3DistanceJoint_SetLengthRange( id, lower, upper );
			break;
		case b3_sphericalJoint:
		{
			float cone = fabsf( upper ) > fabsf( lower ) ? fabsf( upper ) : fabsf( lower );
			b3SphericalJoint_SetConeLimit( id, cone );
			break;
		}
		default:
			break;
	}
}

/// Spherical joints only: twist limit about the frame z axis.
BX_EXPORT void bx_Joint_SetTwistLimits( int slot, int enable, float lower, float upper )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NULL( id ) || b3Joint_GetType( id ) != b3_sphericalJoint )
	{
		return;
	}
	b3SphericalJoint_EnableTwistLimit( id, enable != 0 );
	b3SphericalJoint_SetTwistLimits( id, lower, upper );
}

BX_EXPORT void bx_Joint_EnableMotor( int slot, int flag )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NULL( id ) )
	{
		return;
	}
	switch ( b3Joint_GetType( id ) )
	{
		case b3_revoluteJoint:
			b3RevoluteJoint_EnableMotor( id, flag != 0 );
			break;
		case b3_prismaticJoint:
			b3PrismaticJoint_EnableMotor( id, flag != 0 );
			break;
		case b3_distanceJoint:
			b3DistanceJoint_EnableMotor( id, flag != 0 );
			break;
		case b3_sphericalJoint:
			b3SphericalJoint_EnableMotor( id, flag != 0 );
			break;
		default:
			break;
	}
}

/// Enables the spherical motor with a target relative angular velocity in joint frame A (x, y, z) and a torque limit.
BX_EXPORT void bx_Joint_SetSphericalMotor( int slot, int enable, float x, float y, float z, float maxTorque )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NULL( id ) || b3Joint_GetType( id ) != b3_sphericalJoint )
	{
		return;
	}
	b3SphericalJoint_EnableMotor( id, enable != 0 );
	b3SphericalJoint_SetMaxMotorTorque( id, maxTorque );
	b3SphericalJoint_SetMotorVelocity( id, bxVec3( x, y, z ) );
}

/// Target rotation of a spherical joint's spring: frame B relative to frame A.
BX_EXPORT void bx_Joint_SetSphericalTarget( int slot, float qx, float qy, float qz, float qw )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NON_NULL( id ) && b3Joint_GetType( id ) == b3_sphericalJoint )
	{
		b3SphericalJoint_SetTargetRotation( id, bxQuat( qx, qy, qz, qw ) );
	}
}

BX_EXPORT void bx_Joint_SetMotorSpeed( int slot, float speed )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NULL( id ) )
	{
		return;
	}
	switch ( b3Joint_GetType( id ) )
	{
		case b3_revoluteJoint:
			b3RevoluteJoint_SetMotorSpeed( id, speed );
			break;
		case b3_prismaticJoint:
			b3PrismaticJoint_SetMotorSpeed( id, speed );
			break;
		case b3_distanceJoint:
			b3DistanceJoint_SetMotorSpeed( id, speed );
			break;
		case b3_sphericalJoint:
			// twist about the joint's own axis (frame z), not a world axis
			bx_Joint_SetSphericalMotor( slot, 1, 0.0f, 0.0f, speed, b3SphericalJoint_GetMaxMotorTorque( id ) );
			break;
		default:
			break;
	}
}

BX_EXPORT void bx_Joint_SetMaxMotorForce( int slot, float force )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NULL( id ) )
	{
		return;
	}
	switch ( b3Joint_GetType( id ) )
	{
		case b3_revoluteJoint:
			b3RevoluteJoint_SetMaxMotorTorque( id, force );
			break;
		case b3_prismaticJoint:
			b3PrismaticJoint_SetMaxMotorForce( id, force );
			break;
		case b3_distanceJoint:
			b3DistanceJoint_SetMaxMotorForce( id, force );
			break;
		case b3_sphericalJoint:
			b3SphericalJoint_SetMaxMotorTorque( id, force );
			break;
		default:
			break;
	}
}

BX_EXPORT void bx_Joint_EnableSpring( int slot, int flag )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NULL( id ) )
	{
		return;
	}
	switch ( b3Joint_GetType( id ) )
	{
		case b3_revoluteJoint:
			b3RevoluteJoint_EnableSpring( id, flag != 0 );
			break;
		case b3_prismaticJoint:
			b3PrismaticJoint_EnableSpring( id, flag != 0 );
			break;
		case b3_distanceJoint:
			b3DistanceJoint_EnableSpring( id, flag != 0 );
			break;
		case b3_sphericalJoint:
			b3SphericalJoint_EnableSpring( id, flag != 0 );
			break;
		default:
			break;
	}
}

/// The most torque a revolute joint's spring may use, no limit by default. Other joints ignore it.
BX_EXPORT void bx_Joint_SetMaxSpringTorque( int slot, float torque )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NON_NULL( id ) && b3Joint_GetType( id ) == b3_revoluteJoint )
	{
		b3RevoluteJoint_SetMaxSpringTorque( id, torque );
	}
}

BX_EXPORT void bx_Joint_SetSpring( int slot, float hertz, float dampingRatio )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NULL( id ) )
	{
		return;
	}
	switch ( b3Joint_GetType( id ) )
	{
		case b3_revoluteJoint:
			b3RevoluteJoint_SetSpringHertz( id, hertz );
			b3RevoluteJoint_SetSpringDampingRatio( id, dampingRatio );
			break;
		case b3_prismaticJoint:
			b3PrismaticJoint_SetSpringHertz( id, hertz );
			b3PrismaticJoint_SetSpringDampingRatio( id, dampingRatio );
			break;
		case b3_distanceJoint:
			b3DistanceJoint_SetSpringHertz( id, hertz );
			b3DistanceJoint_SetSpringDampingRatio( id, dampingRatio );
			break;
		case b3_sphericalJoint:
			b3SphericalJoint_SetSpringHertz( id, hertz );
			b3SphericalJoint_SetSpringDampingRatio( id, dampingRatio );
			break;
		case b3_weldJoint:
			b3WeldJoint_SetLinearHertz( id, hertz );
			b3WeldJoint_SetLinearDampingRatio( id, dampingRatio );
			b3WeldJoint_SetAngularHertz( id, hertz );
			b3WeldJoint_SetAngularDampingRatio( id, dampingRatio );
			break;
		default:
			break;
	}
}

/// Position target: revolute angle (radians), prismatic translation, distance length.
BX_EXPORT void bx_Joint_SetTarget( int slot, float target )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NULL( id ) )
	{
		return;
	}
	switch ( b3Joint_GetType( id ) )
	{
		case b3_revoluteJoint:
			b3RevoluteJoint_SetTargetAngle( id, target );
			break;
		case b3_prismaticJoint:
			b3PrismaticJoint_SetTargetTranslation( id, target );
			break;
		case b3_distanceJoint:
			b3DistanceJoint_SetLength( id, target );
			break;
		default:
			break;
	}
}

BX_EXPORT float bx_Joint_GetPosition( int slot )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NULL( id ) )
	{
		return 0.0f;
	}
	switch ( b3Joint_GetType( id ) )
	{
		case b3_revoluteJoint:
			return b3RevoluteJoint_GetAngle( id );
		case b3_prismaticJoint:
			return b3PrismaticJoint_GetTranslation( id );
		case b3_distanceJoint:
			return b3DistanceJoint_GetLength( id );
		default:
			return 0.0f;
	}
}

/// Computes a local frame B on bodyB that coincides in world space with local frame A on bodyA.
/// Reads frame A from scratch[0..6] and the pivot of frame B from scratch[7..9], writes the frame B rotation
/// into scratch[10..13]. Used for joints whose frames must match at creation (wheel, weld).
BX_EXPORT void bx_ComputeAlignedFrameB( int bodyASlot, int bodyBSlot )
{
	bxBody* bodyA = bxGetBody( bodyASlot );
	bxBody* bodyB = bxGetBody( bodyBSlot );
	if ( bodyA == NULL || bodyB == NULL )
	{
		return;
	}
	b3Quat frameA = bxQuat( s_scratch[3], s_scratch[4], s_scratch[5], s_scratch[6] );
	b3Quat qA = b3Body_GetRotation( bodyA->id );
	b3Quat qB = b3Body_GetRotation( bodyB->id );
	b3Quat worldFrame = b3MulQuat( qA, frameA );
	b3Quat frameB = b3NormalizeQuat( b3InvMulQuat( qB, worldFrame ) );
	bxWriteQuat( 10, frameB );
}

BX_EXPORT void bx_WheelJoint_SetSpinMotorSpeed( int slot, float speed )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NON_NULL( id ) && b3Joint_GetType( id ) == b3_wheelJoint )
	{
		b3WheelJoint_SetSpinMotorSpeed( id, speed );
		if ( speed != 0.0f )
		{
			b3Joint_WakeBodies( id );
		}
	}
}

BX_EXPORT void bx_WheelJoint_SetMaxSpinTorque( int slot, float torque )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NON_NULL( id ) && b3Joint_GetType( id ) == b3_wheelJoint )
	{
		b3WheelJoint_SetMaxSpinTorque( id, torque );
	}
}

BX_EXPORT void bx_WheelJoint_EnableSpinMotor( int slot, int flag )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NON_NULL( id ) && b3Joint_GetType( id ) == b3_wheelJoint )
	{
		b3WheelJoint_EnableSpinMotor( id, flag != 0 );
	}
}

BX_EXPORT void bx_WheelJoint_SetTargetSteeringAngle( int slot, float radians )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NON_NULL( id ) && b3Joint_GetType( id ) == b3_wheelJoint )
	{
		b3WheelJoint_SetTargetSteeringAngle( id, radians );
		if ( radians != 0.0f )
		{
			b3Joint_WakeBodies( id );
		}
	}
}

BX_EXPORT void bx_WheelJoint_SetSuspension( int slot, float hertz, float dampingRatio )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NON_NULL( id ) && b3Joint_GetType( id ) == b3_wheelJoint )
	{
		b3WheelJoint_SetSuspensionHertz( id, hertz );
		b3WheelJoint_SetSuspensionDampingRatio( id, dampingRatio );
	}
}

/// Moves the joint's frames on its bodies to scratch[0..13], as bx_CreateJoint reads them.
BX_EXPORT void bx_Joint_SetLocalFrames( int slot )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NON_NULL( id ) )
	{
		b3Joint_SetLocalFrameA( id, bxTransform( s_scratch[0], s_scratch[1], s_scratch[2], s_scratch[3], s_scratch[4], s_scratch[5], s_scratch[6] ) );
		b3Joint_SetLocalFrameB( id, bxTransform( s_scratch[7], s_scratch[8], s_scratch[9], s_scratch[10], s_scratch[11], s_scratch[12], s_scratch[13] ) );
	}
}

// Box3D's mover and pogo joint setters leave sleeping bodies asleep, since its movers never sleep. A joint set up by
// hand can be asleep, and would not answer, so the setters below wake its bodies when a value changes.

/// The velocity a mover joint drives body B to, relative to body A.
BX_EXPORT void bx_MoverJoint_SetLinearVelocity( int slot, float vx, float vy, float vz )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NON_NULL( id ) && b3Joint_GetType( id ) == b3_moverJoint )
	{
		b3Vec3 old = b3MoverJoint_GetLinearVelocity( id );
		if ( old.x != vx || old.y != vy || old.z != vz )
		{
			b3MoverJoint_SetLinearVelocity( id, bxVec3( vx, vy, vz ) );
			b3Joint_WakeBodies( id );
		}
	}
}

/// The force a mover joint may use to reach its velocity, usually in newtons.
BX_EXPORT void bx_MoverJoint_SetMaxForce( int slot, float maxForce )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NON_NULL( id ) && b3Joint_GetType( id ) == b3_moverJoint && b3MoverJoint_GetMaxVelocityForce( id ) != maxForce )
	{
		b3MoverJoint_SetMaxVelocityForce( id, maxForce );
		b3Joint_WakeBodies( id );
	}
}

/// Everything a dynamic mover changes on its pogo joint each update: the unit ground normal, the spring and its force
/// limits. The rest length too, which a crouch shortens.
BX_EXPORT void bx_PogoJoint_Set( int slot, float nx, float ny, float nz, float hertz, float dampingRatio, float restLength,
								 float maxTensionForce, float maxCompressionForce )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NULL( id ) || b3Joint_GetType( id ) != b3_pogoJoint )
	{
		return;
	}
	b3Vec3 normal = b3Normalize( bxVec3( nx, ny, nz ) );
	b3Vec3 oldNormal = b3PogoJoint_GetNormal( id );
	bool changed = oldNormal.x != normal.x || oldNormal.y != normal.y || oldNormal.z != normal.z ||
				   b3PogoJoint_GetSpringHertz( id ) != hertz || b3PogoJoint_GetSpringDampingRatio( id ) != dampingRatio ||
				   b3PogoJoint_GetRestLength( id ) != restLength || b3PogoJoint_GetMaxTensionForce( id ) != maxTensionForce ||
				   b3PogoJoint_GetMaxCompressionForce( id ) != maxCompressionForce;
	if ( changed == false )
	{
		return;
	}
	b3PogoJoint_SetNormal( id, normal );
	b3PogoJoint_SetSpringHertz( id, hertz );
	b3PogoJoint_SetSpringDampingRatio( id, dampingRatio );
	b3PogoJoint_SetRestLength( id, restLength );
	b3PogoJoint_SetMaxTensionForce( id, maxTensionForce );
	b3PogoJoint_SetMaxCompressionForce( id, maxCompressionForce );
	b3Joint_WakeBodies( id );
}

/// A pogo joint's [currentLength, currentSpeed, impulse] to scratch[0..2], the state a new pogo joint warm starts from.
BX_EXPORT void bx_PogoJoint_GetState( int slot )
{
	b3JointId id = bxGetJointId( slot );
	if ( B3_IS_NULL( id ) || b3Joint_GetType( id ) != b3_pogoJoint )
	{
		s_scratch[0] = 0.0f;
		s_scratch[1] = 0.0f;
		s_scratch[2] = 0.0f;
		return;
	}
	s_scratch[0] = b3PogoJoint_GetCurrentLength( id );
	s_scratch[1] = b3PogoJoint_GetCurrentSpeed( id );
	s_scratch[2] = b3PogoJoint_GetImpulse( id );
}

static b3JointId bxGetTireJoint( int slot )
{
	b3JointId id = bxGetJointId( slot );
	return B3_IS_NON_NULL( id ) && b3Joint_GetType( id ) == b3_tireJoint ? id : b3_nullJointId;
}

/// Where the tire meets the ground, usually from a ray cast each step: the point in body A's space, the normal in the
/// world's. A tire that meets another body needs a new joint.
BX_EXPORT void bx_TireJoint_SetContact( int slot, float px, float py, float pz, float nx, float ny, float nz )
{
	b3JointId id = bxGetTireJoint( slot );
	if ( B3_IS_NON_NULL( id ) )
	{
		b3TireJoint_SetContact( id, bxVec3( px, py, pz ), b3Normalize( bxVec3( nx, ny, nz ) ) );
	}
}

/// Turns and moves the wheel's mount: frame B, as bx_CreateJoint reads it, from scratch[0..6].
BX_EXPORT void bx_TireJoint_SetMount( int slot )
{
	b3JointId id = bxGetTireJoint( slot );
	if ( B3_IS_NON_NULL( id ) )
	{
		b3Joint_SetLocalFrameB( id, bxTransform( s_scratch[0], s_scratch[1], s_scratch[2], s_scratch[3], s_scratch[4], s_scratch[5], s_scratch[6] ) );
	}
}

/// The brake's force in newtons, held to what the tire's rolling friction allows.
BX_EXPORT void bx_TireJoint_SetBrakeForce( int slot, float force )
{
	b3JointId id = bxGetTireJoint( slot );
	if ( B3_IS_NON_NULL( id ) )
	{
		b3TireJoint_SetBrakeForce( id, force > 0.0f ? force : 0.0f );
	}
}

/// scratch: [suspensionLength, normalForce, lateralForce, rollingForce, saturated, suspensionImpulse, stopImpulse,
/// lateralImpulse, rollingImpulse], the last four the warm start of a joint that replaces this one. Returns 0, and zeros,
/// when the slot holds no tire joint.
BX_EXPORT int bx_TireJoint_GetState( int slot )
{
	memset( s_scratch, 0, 9 * sizeof( float ) );
	b3JointId id = bxGetTireJoint( slot );
	if ( B3_IS_NULL( id ) )
	{
		return 0;
	}
	s_scratch[0] = b3TireJoint_GetSuspensionLength( id );
	s_scratch[1] = b3TireJoint_GetNormalForce( id );
	s_scratch[2] = b3TireJoint_GetLateralForce( id );
	s_scratch[3] = b3TireJoint_GetRollingForce( id );
	s_scratch[4] = b3TireJoint_IsSaturated( id ) ? 1.0f : 0.0f;
	s_scratch[5] = b3TireJoint_GetSuspensionImpulse( id );
	s_scratch[6] = b3TireJoint_GetStopImpulse( id );
	s_scratch[7] = b3TireJoint_GetLateralImpulse( id );
	s_scratch[8] = b3TireJoint_GetRollingImpulse( id );
	return 1;
}

// ---------------------------------------------------------------------------------------------
// Ray casts
// ---------------------------------------------------------------------------------------------

typedef struct bxRayContext
{
	int ignoreBody;
	int hitSensors;
	int closestOnly;
	int count;
	// the closest hit so far, for ties
	uint64_t bestKey;
	int bestBody;
	int bestIndex;
} bxRayContext;

/// Whether a hit on (key, body, index) wins a tie against the closest so far: the lower feature key, then the lower body
/// slot and shape index, so a tie does not go to whichever shape the broad phase's tree happened to give first.
static int bxHitPrecedes( uint64_t key, int body, int index, uint64_t bestKey, int bestBody, int bestIndex )
{
	if ( key != bestKey )
	{
		return key < bestKey;
	}
	if ( body != bestBody )
	{
		return body < bestBody;
	}
	return index < bestIndex;
}

static bxFloatBuffer s_rayHits;
#define BX_RAY_HIT_STRIDE 11

BX_EXPORT float* bx_RayHitsPtr( void )
{
	return s_rayHits.data;
}

// Each hit's point as [x, y, z] doubles, beside its float record
static bxDoubleBuffer s_rayHitPoints;

BX_EXPORT double* bx_RayHitPointsF64Ptr( void )
{
	return s_rayHitPoints.data;
}

static void bxWriteHitPoint( int index, b3Pos point )
{
	bxDoubleBuffer_Reserve( &s_rayHitPoints, ( index + 1 ) * 3 );
	s_rayHitPoints.data[3 * index + 0] = point.x;
	s_rayHitPoints.data[3 * index + 1] = point.y;
	s_rayHitPoints.data[3 * index + 2] = point.z;
}

static float bxRayCallback( b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, uint64_t userMaterialId, int triangleIndex,
							int childIndex, void* context )
{
	(void)userMaterialId;
	(void)childIndex;
	bxRayContext* ctx = (bxRayContext*)context;
	if ( ctx->hitSensors == 0 && b3Shape_IsSensor( shapeId ) )
	{
		return -1.0f;
	}
	int bodySlot = bxBodySlotFromShape( shapeId );
	if ( bodySlot == 0 || bodySlot == ctx->ignoreBody )
	{
		return -1.0f;
	}
	int shapeIndex = bxShapeIndex( s_bodies + bodySlot, shapeId );
	// The ray is clipped just past the closest hit, not at it, so a shape that ties with it is still reported, and the
	// tie goes by feature key.
	float clip = b3MinFloat( nextafterf( fraction, 2.0f ), 1.0f );
	if ( ctx->closestOnly )
	{
		uint64_t key = b3Shape_GetFeatureKey( shapeId );
		if ( ctx->count > 0 )
		{
			float best = s_rayHits.data[6];
			if ( fraction > best ||
				 ( fraction == best && bxHitPrecedes( key, bodySlot, shapeIndex, ctx->bestKey, ctx->bestBody, ctx->bestIndex ) == 0 ) )
			{
				return b3MinFloat( nextafterf( best, 2.0f ), 1.0f );
			}
		}
		ctx->bestKey = key;
		ctx->bestBody = bodySlot;
		ctx->bestIndex = shapeIndex;
	}
	int index = ctx->closestOnly ? 0 : ctx->count;
	bxFloatBuffer_Reserve( &s_rayHits, ( index + 1 ) * BX_RAY_HIT_STRIDE );
	float* out = s_rayHits.data + index * BX_RAY_HIT_STRIDE;
	out[0] = point.x;
	out[1] = point.y;
	out[2] = point.z;
	out[3] = normal.x;
	out[4] = normal.y;
	out[5] = normal.z;
	out[6] = fraction;
	out[7] = (float)bodySlot;
	out[8] = (float)bxDescSlotFromShape( shapeId );
	out[9] = (float)triangleIndex;
	out[10] = (float)shapeIndex;
	bxWriteHitPoint( index, point );
	ctx->count = ctx->closestOnly ? 1 : ctx->count + 1;
	return ctx->closestOnly ? clip : 1.0f;
}

/// Casts a ray from origin along translation. Returns the number of hits written to bx_RayHitsPtr().
/// Each hit: [px, py, pz, nx, ny, nz, fraction, bodySlot, shapeDesc, triangleIndex, shapeIndex]
BX_EXPORT int bx_World_CastRay( int w, double ox, double oy, double oz, float dx, float dy, float dz, unsigned int categoryBits,
								unsigned int maskBits, int ignoreBody, int hitSensors, int closestOnly )
{
	b3WorldId worldId = bxGetWorld( w );
	if ( B3_IS_NULL( worldId ) )
	{
		return 0;
	}
	bxRayContext ctx = { ignoreBody, hitSensors, closestOnly, 0, 0, 0, 0 };
	b3QueryFilter filter = b3DefaultQueryFilter();
	filter.categoryBits = (uint64_t)categoryBits;
	filter.maskBits = (uint64_t)maskBits;
	b3World_CastRay( worldId, bxPos( ox, oy, oz ), bxVec3( dx, dy, dz ), filter, bxRayCallback, &ctx );
	return ctx.count;
}

typedef struct bxShapeCastContext
{
	int ignoreBody;
	int closestOnly;
	int count;
	float radius;
	b3Vec3 translation;
	// the closest hit so far, for ties
	uint64_t bestKey;
	int bestBody;
	int bestIndex;
} bxShapeCastContext;

// Box3D's shape cast stops where the two cores are max(slop, radii - slop) apart, so that a body moved to the hit is
// left just short of touching: 5 mm short with no radius, 5 mm too deep once the radii pass 1 cm. A query wants the
// touch itself, so each fraction is moved on by the gap left, at the rate the cast closes it along the hit normal.
// Box3D is never told to clip, since it would clip on its own fractions: every hit comes back, and a closest-only cast
// keeps the one that touches first.
static float bxShapeCastCallback( b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, uint64_t userMaterialId,
								  int triangleIndex, int childIndex, void* context )
{
	(void)userMaterialId;
	(void)childIndex;
	bxShapeCastContext* ctx = (bxShapeCastContext*)context;
	if ( b3Shape_IsSensor( shapeId ) )
	{
		return -1.0f;
	}
	int bodySlot = bxBodySlotFromShape( shapeId );
	if ( bodySlot == 0 || bodySlot == ctx->ignoreBody )
	{
		return -1.0f;
	}

	float otherRadius = 0.0f;
	b3ShapeType type = b3Shape_GetType( shapeId );
	if ( type == b3_sphereShape )
	{
		otherRadius = b3Shape_GetSphere( shapeId ).radius;
	}
	else if ( type == b3_capsuleShape )
	{
		otherRadius = b3Shape_GetCapsule( shapeId ).radius;
	}
	float totalRadius = ctx->radius + otherRadius;
	float target = b3MaxFloat( B3_LINEAR_SLOP, totalRadius - B3_LINEAR_SLOP );
	float closing = -b3Dot( ctx->translation, normal );
	float touch = closing > FLT_EPSILON ? fraction + ( target - totalRadius ) / closing : fraction;
	if ( touch > 1.0f )
	{
		// the cast ends before the surfaces meet
		return 1.0f;
	}
	touch = b3MaxFloat( touch, 0.0f );

	int index = ctx->count;
	int shapeIndex = bxShapeIndex( s_bodies + bodySlot, shapeId );
	if ( ctx->closestOnly )
	{
		// a tie goes by feature key, not to whichever shape the tree gave first
		uint64_t key = b3Shape_GetFeatureKey( shapeId );
		if ( ctx->count > 0 &&
			 ( s_rayHits.data[6] < touch ||
			   ( s_rayHits.data[6] == touch && bxHitPrecedes( key, bodySlot, shapeIndex, ctx->bestKey, ctx->bestBody, ctx->bestIndex ) == 0 ) ) )
		{
			return 1.0f;
		}
		ctx->bestKey = key;
		ctx->bestBody = bodySlot;
		ctx->bestIndex = shapeIndex;
		index = 0;
	}
	bxFloatBuffer_Reserve( &s_rayHits, ( index + 1 ) * BX_RAY_HIT_STRIDE );
	float* out = s_rayHits.data + index * BX_RAY_HIT_STRIDE;
	out[0] = (float)point.x;
	out[1] = (float)point.y;
	out[2] = (float)point.z;
	out[3] = normal.x;
	out[4] = normal.y;
	out[5] = normal.z;
	out[6] = touch;
	out[7] = (float)bodySlot;
	out[8] = (float)bxDescSlotFromShape( shapeId );
	out[9] = (float)triangleIndex;
	out[10] = (float)shapeIndex;
	bxWriteHitPoint( index, point );
	ctx->count = ctx->closestOnly ? 1 : ctx->count + 1;
	return 1.0f;
}

/// Casts a convex shape, the hull of `count` points (xyz floats, relative to the origin) grown by `radius`, from the
/// origin along the translation. The origin is given in doubles so a cast stays precise far from the world origin in a
/// double precision build. Hits are written to bx_RayHitsPtr() as bx_World_CastRay writes them: the fraction is how far
/// along the translation the shape goes before its surface touches, and the point is where. Returns the hit count.
BX_EXPORT int bx_World_CastShape( int w, double ox, double oy, double oz, const float* points, int count, float radius, float dx,
								  float dy, float dz, unsigned int categoryBits, unsigned int maskBits, int ignoreBody, int closestOnly )
{
	b3WorldId worldId = bxGetWorld( w );
	if ( B3_IS_NULL( worldId ) || count <= 0 || count > B3_MAX_SHAPE_CAST_POINTS )
	{
		return 0;
	}
	bxShapeCastContext ctx = { ignoreBody, closestOnly, 0, radius, bxVec3( dx, dy, dz ), 0, 0, 0 };
	b3QueryFilter filter = b3DefaultQueryFilter();
	filter.categoryBits = (uint64_t)categoryBits;
	filter.maskBits = (uint64_t)maskBits;
	b3ShapeProxy proxy = { (const b3Vec3*)points, count, radius };
	b3World_CastShape( worldId, bxPos( ox, oy, oz ), &proxy, bxVec3( dx, dy, dz ), filter, bxShapeCastCallback, &ctx );
	return ctx.count;
}

static bxFloatBuffer s_overlaps;
#define BX_OVERLAP_STRIDE 3

BX_EXPORT float* bx_OverlapsPtr( void )
{
	return s_overlaps.data;
}

typedef struct bxOverlapContext
{
	int ignoreBody;
	int count;
} bxOverlapContext;

static bool bxOverlapCallback( b3ShapeId shapeId, void* context )
{
	bxOverlapContext* ctx = (bxOverlapContext*)context;
	if ( b3Shape_IsSensor( shapeId ) )
	{
		return true;
	}
	int bodySlot = bxBodySlotFromShape( shapeId );
	if ( bodySlot == 0 || bodySlot == ctx->ignoreBody )
	{
		return true;
	}
	bxFloatBuffer_Reserve( &s_overlaps, ( ctx->count + 1 ) * BX_OVERLAP_STRIDE );
	float* out = s_overlaps.data + ctx->count * BX_OVERLAP_STRIDE;
	out[0] = (float)bodySlot;
	out[1] = (float)bxShapeIndex( s_bodies + bodySlot, shapeId );
	out[2] = (float)bxDescSlotFromShape( shapeId );
	ctx->count += 1;
	return true;
}

/// Every shape the convex shape (the hull of `count` points relative to the origin, grown by `radius`) overlaps,
/// written to bx_OverlapsPtr() as [bodySlot, shapeIndex, shapeDesc]. Returns the count.
BX_EXPORT int bx_World_OverlapShape( int w, double ox, double oy, double oz, const float* points, int count, float radius,
									 unsigned int categoryBits, unsigned int maskBits, int ignoreBody )
{
	b3WorldId worldId = bxGetWorld( w );
	if ( B3_IS_NULL( worldId ) || count <= 0 || count > B3_MAX_SHAPE_CAST_POINTS )
	{
		return 0;
	}
	bxOverlapContext ctx = { ignoreBody, 0 };
	b3QueryFilter filter = b3DefaultQueryFilter();
	filter.categoryBits = (uint64_t)categoryBits;
	filter.maskBits = (uint64_t)maskBits;
	b3ShapeProxy proxy = { (const b3Vec3*)points, count, radius };
	b3World_OverlapShape( worldId, bxPos( ox, oy, oz ), &proxy, filter, bxOverlapCallback, &ctx );
	return ctx.count;
}

// ---------------------------------------------------------------------------------------------
// Character movers
// ---------------------------------------------------------------------------------------------

// A geometric mover is a capsule moved by casting and by solving collision planes, Box3D's b3World_CollideMover,
// b3SolvePlanes, b3World_CastMover and b3ClipVector. The planes live here between those calls so a mover update
// marshals nothing, and JavaScript reads or softens them through bx_MoverPlanesPtr().
#define BX_MOVER_PLANE_CAPACITY 16
#define BX_MOVER_PLANE_STRIDE 12

// Each plane: [nx, ny, nz, offset, pushLimit, push, clipVelocity, px, py, pz, bodySlot, shapeIndex]. The normal points
// at the mover and the offset is along it from the origin the planes were gathered at, as is the point, the closest
// point on the shape. pushLimit is FLT_MAX for a rigid plane, push is what b3SolvePlanes moved the mover by.
static float s_moverPlanes[BX_MOVER_PLANE_CAPACITY * BX_MOVER_PLANE_STRIDE];

BX_EXPORT float* bx_MoverPlanesPtr( void )
{
	return s_moverPlanes;
}

BX_EXPORT int bx_GetMoverPlaneCapacity( void )
{
	return BX_MOVER_PLANE_CAPACITY;
}

typedef struct bxMoverContext
{
	int ignoreBody;
	int capacity;
	int count;
} bxMoverContext;

// The shapes a mover meets: not sensors, and not the body it ignores, which is the one a dynamic mover is or a
// kinematic proxy that follows a geometric one.
static bool bxMoverFilter( b3ShapeId shapeId, void* context )
{
	bxMoverContext* ctx = (bxMoverContext*)context;
	if ( b3Shape_IsSensor( shapeId ) )
	{
		return false;
	}
	int bodySlot = bxBodySlotFromShape( shapeId );
	return bodySlot != 0 && bodySlot != ctx->ignoreBody;
}

static bool bxMoverPlaneCallback( b3ShapeId shapeId, const b3PlaneResult* planes, int planeCount, void* context )
{
	bxMoverContext* ctx = (bxMoverContext*)context;
	if ( bxMoverFilter( shapeId, context ) == false )
	{
		// skip these planes and look for more
		return true;
	}
	int bodySlot = bxBodySlotFromShape( shapeId );
	int shapeIndex = bxShapeIndex( s_bodies + bodySlot, shapeId );
	for ( int i = 0; i < planeCount && ctx->count < ctx->capacity; ++i )
	{
		float* out = s_moverPlanes + ctx->count * BX_MOVER_PLANE_STRIDE;
		out[0] = planes[i].plane.normal.x;
		out[1] = planes[i].plane.normal.y;
		out[2] = planes[i].plane.normal.z;
		out[3] = planes[i].plane.offset;
		out[4] = FLT_MAX;
		out[5] = 0.0f;
		out[6] = 1.0f;
		out[7] = planes[i].point.x;
		out[8] = planes[i].point.y;
		out[9] = planes[i].point.z;
		out[10] = (float)bodySlot;
		out[11] = (float)shapeIndex;
		ctx->count += 1;
	}
	return ctx->count < ctx->capacity;
}

/// Gathers the collision planes between the capsule (c1, c2, radius, relative to the origin) and the world, at most
/// `capacity` of them (and BX_MOVER_PLANE_CAPACITY), into bx_MoverPlanesPtr(). Returns the count.
BX_EXPORT int bx_World_CollideMover( int w, double ox, double oy, double oz, float c1x, float c1y, float c1z, float c2x, float c2y,
									 float c2z, float radius, unsigned int categoryBits, unsigned int maskBits, int ignoreBody,
									 int capacity )
{
	b3WorldId worldId = bxGetWorld( w );
	if ( B3_IS_NULL( worldId ) )
	{
		return 0;
	}
	bxMoverContext ctx = { ignoreBody, b3ClampInt( capacity, 0, BX_MOVER_PLANE_CAPACITY ), 0 };
	b3QueryFilter filter = b3DefaultQueryFilter();
	filter.categoryBits = (uint64_t)categoryBits;
	filter.maskBits = (uint64_t)maskBits;
	b3Capsule mover = { bxVec3( c1x, c1y, c1z ), bxVec3( c2x, c2y, c2z ), radius };
	b3World_CollideMover( worldId, bxPos( ox, oy, oz ), &mover, filter, bxMoverPlaneCallback, &ctx );
	return ctx.count;
}

static int bxReadMoverPlanes( b3CollisionPlane* planes, int count )
{
	count = b3ClampInt( count, 0, BX_MOVER_PLANE_CAPACITY );
	for ( int i = 0; i < count; ++i )
	{
		const float* in = s_moverPlanes + i * BX_MOVER_PLANE_STRIDE;
		planes[i].plane.normal = bxVec3( in[0], in[1], in[2] );
		planes[i].plane.offset = in[3];
		planes[i].pushLimit = in[4];
		planes[i].push = in[5];
		planes[i].clipVelocity = in[6] != 0.0f;
	}
	return count;
}

/// Box3D's plane solver on the first `count` planes in bx_MoverPlanesPtr(): the translation closest to (dx, dy, dz)
/// that the planes allow, to scratch[0..2]. Writes each plane's push back. Returns the iteration count.
BX_EXPORT int bx_SolveMoverPlanes( float dx, float dy, float dz, int count )
{
	b3CollisionPlane planes[BX_MOVER_PLANE_CAPACITY];
	count = bxReadMoverPlanes( planes, count );
	b3PlaneSolverResult result = b3SolvePlanes( bxVec3( dx, dy, dz ), planes, count );
	for ( int i = 0; i < count; ++i )
	{
		s_moverPlanes[i * BX_MOVER_PLANE_STRIDE + 5] = planes[i].push;
	}
	bxWriteVec3( 0, result.delta );
	return result.iterationCount;
}

/// The vector (vx, vy, vz) clipped against the first `count` planes in bx_MoverPlanesPtr(), to scratch[0..2]. Planes
/// that did not push, or that do not clip velocity, are skipped.
BX_EXPORT void bx_ClipMoverVector( float vx, float vy, float vz, int count )
{
	b3CollisionPlane planes[BX_MOVER_PLANE_CAPACITY];
	count = bxReadMoverPlanes( planes, count );
	bxWriteVec3( 0, b3ClipVector( bxVec3( vx, vy, vz ), planes, count ) );
}

/// Casts the capsule (c1, c2, radius, relative to the origin) along the translation, sliding along what it meets
/// rather than stopping at its first touch, and returns the fraction of the translation it may move.
BX_EXPORT float bx_World_CastMover( int w, double ox, double oy, double oz, float c1x, float c1y, float c1z, float c2x, float c2y,
									float c2z, float radius, float dx, float dy, float dz, unsigned int categoryBits,
									unsigned int maskBits, int ignoreBody )
{
	b3WorldId worldId = bxGetWorld( w );
	if ( B3_IS_NULL( worldId ) )
	{
		return 1.0f;
	}
	bxMoverContext ctx = { ignoreBody, 0, 0 };
	b3QueryFilter filter = b3DefaultQueryFilter();
	filter.categoryBits = (uint64_t)categoryBits;
	filter.maskBits = (uint64_t)maskBits;
	b3Capsule mover = { bxVec3( c1x, c1y, c1z ), bxVec3( c2x, c2y, c2z ), radius };
	return b3World_CastMover( worldId, bxPos( ox, oy, oz ), &mover, bxVec3( dx, dy, dz ), filter, bxMoverFilter, &ctx );
}

/// A geometric mover moving at (vx, vy, vz) pushes the dynamic body it touches at the world point, along the unit
/// normal from the mover into the body: the impulse a contact would apply to stop the body closing on the mover, all
/// of it on the body, as though the mover's mass were infinite. A separating body is left alone. Returns the impulse.
BX_EXPORT float bx_Body_PushFromMover( int slot, double px, double py, double pz, float nx, float ny, float nz, float vx, float vy,
									   float vz )
{
	BX_BODY_RET( slot, 0.0f );
	if ( b3Body_GetType( body->id ) != b3_dynamicBody )
	{
		return 0.0f;
	}

	b3Pos point = bxPos( px, py, pz );
	b3Vec3 normal = bxVec3( nx, ny, nz );
	float invMass = b3Body_GetInverseMass( body->id );
	b3Matrix3 invI = b3Body_GetWorldInverseRotationalInertia( body->id );
	b3Vec3 r = b3SubPos( point, b3Body_GetWorldCenter( body->id ) );

	b3Vec3 rn = b3Cross( r, normal );
	float k = invMass + b3Dot( rn, b3MulMV( invI, rn ) );
	float normalMass = k > 0.0f ? 1.0f / k : 0.0f;

	b3Vec3 v = b3Body_GetLinearVelocity( body->id );
	b3Vec3 w = b3Body_GetAngularVelocity( body->id );
	b3Vec3 vr = b3Add( v, b3Cross( w, r ) );
	float vn = b3Dot( b3Sub( vr, bxVec3( vx, vy, vz ) ), normal );

	float impulse = b3MaxFloat( -normalMass * vn, 0.0f );
	if ( impulse > 0.0f )
	{
		b3Body_ApplyLinearImpulse( body->id, b3MulSV( impulse, normal ), point, true );
	}
	return impulse;
}

static bxFloatBuffer s_geometry;

BX_EXPORT float* bx_GeometryPtr( void )
{
	return s_geometry.data;
}

/// The geometry of the body's shape `index`, in the body's frame, written to bx_GeometryPtr(): a sphere as
/// [cx, cy, cz, radius], a capsule as [x1, y1, z1, x2, y2, z2, radius], a hull as its points, three floats each. Returns
/// the float count, 0 when there is no such shape or it is of another kind (bx_Body_GetShapeInfo says which).
BX_EXPORT int bx_Body_GetShapeGeometry( int slot, int index )
{
	s_geometry.count = 0;
	b3ShapeId shapeId = bxBodyShape( slot, index );
	if ( B3_IS_NULL( shapeId ) )
	{
		return 0;
	}
	switch ( b3Shape_GetType( shapeId ) )
	{
		case b3_sphereShape:
		{
			b3Sphere s = b3Shape_GetSphere( shapeId );
			bxFloatBuffer_Reserve( &s_geometry, 4 );
			float* out = s_geometry.data;
			out[0] = s.center.x;
			out[1] = s.center.y;
			out[2] = s.center.z;
			out[3] = s.radius;
			s_geometry.count = 4;
			break;
		}
		case b3_capsuleShape:
		{
			b3Capsule c = b3Shape_GetCapsule( shapeId );
			bxFloatBuffer_Reserve( &s_geometry, 7 );
			float* out = s_geometry.data;
			out[0] = c.center1.x;
			out[1] = c.center1.y;
			out[2] = c.center1.z;
			out[3] = c.center2.x;
			out[4] = c.center2.y;
			out[5] = c.center2.z;
			out[6] = c.radius;
			s_geometry.count = 7;
			break;
		}
		case b3_hullShape:
		{
			const b3HullData* hull = b3Shape_GetHull( shapeId );
			const b3Vec3* points = b3GetHullPoints( hull );
			bxFloatBuffer_Reserve( &s_geometry, 3 * hull->vertexCount );
			memcpy( s_geometry.data, points, (size_t)hull->vertexCount * sizeof( b3Vec3 ) );
			s_geometry.count = 3 * hull->vertexCount;
			break;
		}
		default:
			break;
	}
	return s_geometry.count;
}

// ---------------------------------------------------------------------------------------------
// Memory snapshots (src/box3dSnapshot.ts)
// ---------------------------------------------------------------------------------------------
//
// Everything a single threaded module holds - every world in it with its bodies, shapes, joints, contacts and their
// warm starts, the shim's slots and shape descriptions, and the allocator's books - lies in its linear memory below
// the break, and nothing of it anywhere else: the one mutable wasm global, the stack pointer, is at its base whenever
// JavaScript runs, and dlmalloc is built never to trim, so nothing is written above the break. A copy of [0, break)
// taken between steps and written back later puts the module back as it was, so the steps that follow are the ones
// that followed then, to the bit. The break and the heap's base are what JavaScript cannot read for itself.

#include <emscripten/heap.h>
#include <unistd.h>

extern unsigned char __heap_base;

/// The break: bytes from 0 to the end of the memory the module's state lies in.
BX_EXPORT uint32_t bx_Memory_End( void )
{
	return (uint32_t)(uintptr_t)sbrk( 0 );
}

/// Where the heap begins, past the static data and the stack: a snapshot is written back only into a build whose heap
/// begins where the one it was taken on did.
BX_EXPORT uint32_t bx_Memory_Base( void )
{
	return (uint32_t)(uintptr_t)&__heap_base;
}

/// Grows the memory to hold `bytes`, as a fresh instance must to take a larger snapshot, without the allocator. Returns
/// 1 when it holds them.
BX_EXPORT int bx_Memory_Reserve( uint32_t bytes )
{
	return emscripten_resize_heap( (size_t)bytes ) ? 1 : 0;
}
