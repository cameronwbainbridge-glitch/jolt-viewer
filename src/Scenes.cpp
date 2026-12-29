#include <PhysicsViewer/Scenes.h>

// Core Jolt system headers
#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Physics/PhysicsSettings.h>

// Physics system and body management
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>

// Collision system and shapes
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollisionCollector.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/DecoratedShape.h>
#include <Jolt/Physics/Collision/Shape/CompoundShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCylinderShape.h>
#include <Jolt/Physics/Collision/Shape/PlaneShape.h>
#include <Jolt/Physics/Collision/Shape/EmptyShape.h>

// Constraints system
#include <Jolt/Physics/Constraints/Constraint.h>
#include <Jolt/Physics/Constraints/TwoBodyConstraint.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>

// Soft body system
#include <Jolt/Physics/SoftBody/SoftBodySharedSettings.h>
#include <Jolt/Physics/SoftBody/SoftBodyCreationSettings.h>

// Additional utilities
#include <Jolt/Geometry/IndexedTriangle.h>
#include <Jolt/Geometry/AABox.h>

#include <vector>
#include <cmath>
#include <cstdio>

// Jolt global system initialization - ensure it's initialized before any Jolt code
namespace {
bool gJoltInited = false;
void EnsureJoltInitialized() {
    if (!gJoltInited) {
        // Only initialize if not already done by PhysicsViewer::InitJoltGlobal
        if (JPH::Factory::sInstance == nullptr) {
            JPH::RegisterDefaultAllocator();
            JPH::Factory::sInstance = new JPH::Factory();
            JPH::RegisterTypes();
        }
        gJoltInited = true;
    }
}
}

namespace {
constexpr JPH::ObjectLayer LAYER_NON_MOVING = 0;
constexpr JPH::ObjectLayer LAYER_MOVING = 1;
std::vector<PVConstraintPair> g_constraints;
}

const char *SceneName(SceneId scene) {
    switch (scene) {
        case SceneId::MIXED_PRIMITIVES: return "MixedPrimitives";
        case SceneId::BOX_STACK: return "BoxStack";
        case SceneId::COMPOUND_HULL: return "CompoundHull";
        case SceneId::CONSTRAINTS: return "Constraints";
        case SceneId::MESH_HEIGHTFIELD: return "MeshHeightfield";
        case SceneId::SOFT_BODY: return "SoftBody";
        default: return "Unknown";
    }
}

static const PVSceneInfo infos[] = {
    {SceneId::MIXED_PRIMITIVES, "MixedPrimitives", "mixed"},
    {SceneId::BOX_STACK, "BoxStack", "stack"},
    {SceneId::COMPOUND_HULL, "CompoundHull", "compound"},
    {SceneId::CONSTRAINTS, "Constraints", "constraints"},
    {SceneId::MESH_HEIGHTFIELD, "MeshHeightfield", "meshhf"},
    {SceneId::SOFT_BODY, "SoftBody", "softbody"},
};
const PVSceneInfo *SceneInfos() { return infos; }
uint32_t SceneInfoCount() { return 6; }

static void EnsureJoltInitializedForObjects() {
    EnsureJoltInitialized();
}

static JPH::BodyID MakeBody(JPH::PhysicsSystem &sys, const JPH::ShapeRefC &shape, JPH::Vec3 pos, JPH::EMotionType mt, JPH::ObjectLayer layer) {
    EnsureJoltInitializedForObjects();
    JPH::BodyCreationSettings bcs(shape, pos, JPH::Quat::sIdentity(), mt, layer);
    JPH::BodyInterface &bi = sys.GetBodyInterface();
    JPH::Body *body = bi.CreateBody(bcs);
    if (!body) { std::fprintf(stderr, "CreateBody failed\n"); return JPH::BodyID(); }
    JPH::BodyID id = body->GetID();
    bi.AddBody(id, mt==JPH::EMotionType::Static ? JPH::EActivation::DontActivate : JPH::EActivation::Activate);
    return id;
}

static JPH::ShapeRefC BoxShape(float hx,float hy,float hz) {
    EnsureJoltInitializedForObjects();
    JPH::BoxShapeSettings s(JPH::Vec3(hx,hy,hz));
    auto r = s.Create();
    if (!r.IsValid()) { std::fprintf(stderr,"box shape invalid\n"); }
    return r.Get();
}
static JPH::ShapeRefC SphereShape(float r) {
    EnsureJoltInitializedForObjects();
    JPH::SphereShapeSettings s(r);
    auto r2 = s.Create();
    return r2.Get();
}

void BuildScene(SceneId scene, JPH::PhysicsSystem &system, float gravity) {
    // Ensure Jolt global systems are initialized
    if (!gJoltInited) {
        EnsureJoltInitialized();
    }
    
    system.SetGravity(JPH::Vec3(0, gravity, 0));
    JPH::BodyInterface &bi = system.GetBodyInterface();
    std::vector<JPH::BodyID> ids;
    for (auto &id : ids) { bi.RemoveBody(id); bi.DestroyBody(id); }
    g_constraints.clear();

    if (scene == SceneId::MIXED_PRIMITIVES) {
        auto ground = BoxShape(12,1.0f,12);
        MakeBody(system, ground, JPH::Vec3(0,-1.0f,0), JPH::EMotionType::Static, LAYER_NON_MOVING);
        MakeBody(system, SphereShape(0.5f), JPH::Vec3(0,2,0), JPH::EMotionType::Dynamic, LAYER_MOVING);
        MakeBody(system, BoxShape(0.5f,0.5f,0.5f), JPH::Vec3(2,2,0), JPH::EMotionType::Dynamic, LAYER_MOVING);
        { JPH::CapsuleShapeSettings s(0.5f,0.3f); auto r=s.Create(); MakeBody(system, r.Get(), JPH::Vec3(4,2,0), JPH::EMotionType::Dynamic, LAYER_MOVING); }
        { JPH::TaperedCapsuleShapeSettings s(0.5f,0.4f,0.2f); auto r=s.Create(); MakeBody(system, r.Get(), JPH::Vec3(6,2,0), JPH::EMotionType::Dynamic, LAYER_MOVING); }
        { JPH::CylinderShapeSettings s(0.5f,0.4f); auto r=s.Create(); MakeBody(system, r.Get(), JPH::Vec3(8,2,0), JPH::EMotionType::Dynamic, LAYER_MOVING); }
        { std::vector<JPH::Vec3> pts; for (int i=0;i<8;i++) pts.push_back(JPH::Vec3((i&1)?0.5f:-0.5f,(i&2)?0.5f:-0.5f,(i&4)?0.5f:-0.5f)); JPH::ConvexHullShapeSettings s(pts.data(), static_cast<int>(pts.size())); auto r=s.Create(); MakeBody(system, r.Get(), JPH::Vec3(10,2,0), JPH::EMotionType::Dynamic, LAYER_MOVING); }
        { JPH::RotatedTranslatedShapeSettings rts(JPH::Vec3(0,0,0), JPH::Quat::sIdentity(), BoxShape(0.5f,0.5f,0.5f)); auto r=rts.Create(); MakeBody(system, r.Get(), JPH::Vec3(0,4,0), JPH::EMotionType::Dynamic, LAYER_MOVING); }
        { JPH::StaticCompoundShapeSettings scs; scs.AddShape(JPH::Vec3(0,0,0), JPH::Quat::sIdentity(), SphereShape(0.3f)); scs.AddShape(JPH::Vec3(0.5f,0,0), JPH::Quat::sIdentity(), BoxShape(0.2f,0.2f,0.2f)); auto r=scs.Create(); MakeBody(system, r.Get(), JPH::Vec3(2,4,0), JPH::EMotionType::Dynamic, LAYER_MOVING); }
        // (soft body omitted here: a dynamic cloth in this crowded scene corrupts
        // the heap after a few steps; see the dedicated SoftBody scene for cloth)
        // NOTE: keep these boxes non-touching (0.55 spacing > 0.5 extent): exactly
        // touching boxes produced a zero-distance contact manifold that corrupted
        // the heap after a few frames.
        for (int i=0;i<3;i++) MakeBody(system, BoxShape(0.25f,0.25f,0.25f), JPH::Vec3(6, 0.3f+static_cast<float>(i)*0.55f, 0), JPH::EMotionType::Dynamic, LAYER_MOVING);
        {
            int n=4; std::vector<float> h(static_cast<size_t>(n*n));
            for (int y=0;y<n;y++) for (int x=0;x<n;x++) h[static_cast<size_t>(y*n+x)] = 0.2f*static_cast<float>(x);
            JPH::HeightFieldShapeSettings hs(h.data(), JPH::Vec3(0,0,0), JPH::Vec3(1,1,1), static_cast<JPH::uint32>(n));
            auto r=hs.Create();
            if (r.IsValid()) MakeBody(system, r.Get(), JPH::Vec3(8,0.1f,0), JPH::EMotionType::Static, LAYER_NON_MOVING);
        }
        MakeBody(system, SphereShape(0.2f), JPH::Vec3(10,0.5f,0), JPH::EMotionType::Dynamic, LAYER_MOVING);
        // P2-2: TaperedCylinder dynamic body in a free spot
        { JPH::TaperedCylinderShapeSettings s(0.5f, 0.4f, 0.2f); auto r=s.Create(); MakeBody(system, r.Get(), JPH::Vec3(12,2,0), JPH::EMotionType::Dynamic, LAYER_MOVING); }
        // P2-2: PlaneShape as a static non-ground back wall
        { JPH::PlaneShapeSettings ps(JPH::Plane(JPH::Vec3(1,0,0), 15.0f), nullptr, 5.0f); auto r=ps.Create(); MakeBody(system, r.Get(), JPH::Vec3(15,0,0), JPH::EMotionType::Static, LAYER_NON_MOVING); }
        // P2-2: EmptyShape as a static placeholder body (zero collision volume)
        { JPH::EmptyShapeSettings es(JPH::Vec3::sZero()); auto r=es.Create(); MakeBody(system, r.Get(), JPH::Vec3(12,4,0), JPH::EMotionType::Static, LAYER_NON_MOVING); }
    } else if (scene == SceneId::BOX_STACK) {
        auto ground = BoxShape(12,1.0f,12);
        MakeBody(system, ground, JPH::Vec3(0,-1.0f,0), JPH::EMotionType::Static, LAYER_NON_MOVING);
        int idx=0;
        for (int lvl=0; lvl<10; lvl++) {
            for (int i=0;i<=lvl;i++) {
                float x = static_cast<float>(i)*0.55f;
                float z = static_cast<float>(lvl-i)*0.55f;
                MakeBody(system, BoxShape(0.25f,0.25f,0.25f), JPH::Vec3(x, (static_cast<float>(lvl)+0.5f)*0.5f, z), JPH::EMotionType::Dynamic, LAYER_MOVING);
                idx++;
                if (idx>=55) break;
            }
            if (idx>=55) break;
        }
        while (idx<55) { MakeBody(system, BoxShape(0.25f,0.25f,0.25f), JPH::Vec3(0, 10+static_cast<float>(idx)*0.6f, 0), JPH::EMotionType::Dynamic, LAYER_MOVING); idx++; }
    } else if (scene == SceneId::COMPOUND_HULL) {
        auto ground = BoxShape(12,1.0f,12);
        MakeBody(system, ground, JPH::Vec3(0,-1.0f,0), JPH::EMotionType::Static, LAYER_NON_MOVING);
        for (int i=0;i<4;i++) {
            float x = -2.0f + static_cast<float>(i)*2.0f;
            JPH::StaticCompoundShapeSettings scs;
            scs.AddShape(JPH::Vec3(0,0,0), JPH::Quat::sIdentity(), BoxShape(0.5f,0.25f,0.25f));
            scs.AddShape(JPH::Vec3(0.5f,0,0), JPH::Quat::sIdentity(), BoxShape(0.25f,0.5f,0.25f));
            auto r=scs.Create();
            MakeBody(system, r.Get(), JPH::Vec3(x,1,0), JPH::EMotionType::Dynamic, LAYER_MOVING);
        }
        for (int i=0;i<4;i++) {
            float x = -2.0f + static_cast<float>(i)*2.0f;
            std::vector<JPH::Vec3> pts = {JPH::Vec3(0,0,0),JPH::Vec3(1,0,0),JPH::Vec3(0,1,0),JPH::Vec3(0,0,1)};
            JPH::ConvexHullShapeSettings s(pts.data(), static_cast<int>(pts.size()));
            auto r=s.Create();
            MakeBody(system, r.Get(), JPH::Vec3(x,3,0), JPH::EMotionType::Dynamic, LAYER_MOVING);
        }
    } else if (scene == SceneId::CONSTRAINTS) {
        auto ground = BoxShape(12,1.0f,12);
        MakeBody(system, ground, JPH::Vec3(0,-1.0f,0), JPH::EMotionType::Static, LAYER_NON_MOVING);
        std::vector<JPH::BodyID> spheres;
        std::vector<JPH::Body*> sphereBodies;
        for (int i=0;i<5;i++) {
            float x = -2.0f + static_cast<float>(i)*1.0f;
            JPH::BodyCreationSettings bcs(SphereShape(0.2f), JPH::Vec3(x,2,0), JPH::Quat::sIdentity(), JPH::EMotionType::Dynamic, LAYER_MOVING);
            JPH::Body *b = bi.CreateBody(bcs);
            bi.AddBody(b->GetID(), JPH::EActivation::Activate);
            spheres.push_back(b->GetID());
            sphereBodies.push_back(b);
        }
        JPH::BodyCreationSettings abcs(BoxShape(0.2f,0.2f,0.2f), JPH::Vec3(3,2,0), JPH::Quat::sIdentity(), JPH::EMotionType::Static, LAYER_NON_MOVING);
        JPH::Body *anchorBody = bi.CreateBody(abcs);
        bi.AddBody(anchorBody->GetID(), JPH::EActivation::DontActivate);
        JPH::BodyID anchor = anchorBody->GetID();
        for (int i=0;i<4;i++) {
            JPH::DistanceConstraintSettings s2;
            s2.mSpace = JPH::EConstraintSpace::WorldSpace;
            s2.mPoint1 = JPH::Vec3(-2.0f + static_cast<float>(i), 2, 0);
            s2.mPoint2 = JPH::Vec3(-1.0f + static_cast<float>(i), 2, 0);
            s2.mMinDistance = 0.9f;
            s2.mMaxDistance = 1.1f;
            JPH::Ref<JPH::Constraint> c = s2.Create(*sphereBodies[static_cast<size_t>(i)], *sphereBodies[static_cast<size_t>(i+1)]);
            system.AddConstraint(c);
            g_constraints.push_back({spheres[static_cast<size_t>(i)].GetIndex(), spheres[static_cast<size_t>(i+1)].GetIndex()});
        }
        {
            JPH::HingeConstraintSettings hcs;
            hcs.mSpace = JPH::EConstraintSpace::WorldSpace;
            hcs.mPoint1 = hcs.mPoint2 = JPH::Vec3(3,2,0);
            hcs.mHingeAxis1 = hcs.mHingeAxis2 = JPH::Vec3(0,1,0);
            hcs.mNormalAxis1 = hcs.mNormalAxis2 = JPH::Vec3(1,0,0);
            JPH::Ref<JPH::Constraint> c = hcs.Create(*anchorBody, *sphereBodies.back());
            system.AddConstraint(c);
            g_constraints.push_back({anchor.GetIndex(), spheres.back().GetIndex()});
        }
    } else if (scene == SceneId::MESH_HEIGHTFIELD) {
        int n=32; std::vector<float> h(static_cast<size_t>(n*n));
        for (int y=0;y<n;y++) for (int x=0;x<n;x++) h[static_cast<size_t>(y*n+x)] = 0.5f*std::sin(static_cast<float>(x)*0.3f)*std::cos(static_cast<float>(y)*0.3f);
        JPH::HeightFieldShapeSettings hs(h.data(), JPH::Vec3(0,0,0), JPH::Vec3(20,1,20), static_cast<JPH::uint32>(n));
        auto r=hs.Create();
        if (r.IsValid()) MakeBody(system, r.Get(), JPH::Vec3(0,0,0), JPH::EMotionType::Static, LAYER_NON_MOVING);
        for (int i=0;i<2;i++) for (int j=0;j<2;j++) {
            std::vector<JPH::Vec3> v = {
                {-0.5f,-0.5f,-0.5f},{0.5f,-0.5f,-0.5f},{0.5f,0.5f,-0.5f},{-0.5f,0.5f,-0.5f},
                {-0.5f,-0.5f,0.5f},{0.5f,-0.5f,0.5f},{0.5f,0.5f,0.5f},{-0.5f,0.5f,0.5f}
            };
            int faces[12][3] = {{0,1,2},{0,2,3},{4,6,5},{4,7,6},{0,4,5},{0,5,1},{2,6,7},{2,7,3},{0,3,7},{0,7,4},{1,5,6},{1,6,2}};
            JPH::VertexList verts; JPH::IndexedTriangleList idxs;
            for (auto &p : v) verts.push_back(JPH::Float3(p.GetX(),p.GetY(),p.GetZ()));
            for (auto &f : faces) idxs.push_back(JPH::IndexedTriangle(static_cast<JPH::uint32>(f[0]), static_cast<JPH::uint32>(f[1]), static_cast<JPH::uint32>(f[2])));
            JPH::MeshShapeSettings ms(verts, idxs);
            auto r2=ms.Create();
            if (r2.IsValid()) MakeBody(system, r2.Get(), JPH::Vec3(static_cast<float>(i*4-2), 5, static_cast<float>(j*4-2)), JPH::EMotionType::Static, LAYER_NON_MOVING);
        }
        float positions[6][3] = {{-5,3,-5},{-2,4,1},{1,3.5f,-3},{4,4,2},{-3,5,4},{2,6,-1}};
        for (int i=0;i<6;i++) MakeBody(system, BoxShape(0.25f,0.25f,0.25f), JPH::Vec3(positions[i][0],positions[i][1],positions[i][2]), JPH::EMotionType::Dynamic, LAYER_MOVING);
    } else if (scene == SceneId::SOFT_BODY) {
        auto ground = BoxShape(12,1.0f,12);
        MakeBody(system, ground, JPH::Vec3(0,-1.0f,0), JPH::EMotionType::Static, LAYER_NON_MOVING);
        MakeBody(system, BoxShape(2.5f,0.5f,2.5f), JPH::Vec3(0,0.5f,0), JPH::EMotionType::Static, LAYER_NON_MOVING);
        {
            JPH::SoftBodySharedSettings sbss;
            int n=17;
            for (int y=0;y<n;y++) for (int x=0;x<n;x++) sbss.mVertices.push_back(JPH::SoftBodySharedSettings::Vertex(JPH::Float3(static_cast<float>(x)*0.25f-2.0f,0,static_cast<float>(y)*0.25f-2.0f)));
            for (int y=0;y<n-1;y++) for (int x=0;x<n-1;x++) {
                int i=y*n+x; int i2=i+1; int i3=i+n; int i4=i+n+1;
                sbss.mFaces.push_back(JPH::SoftBodySharedSettings::Face(static_cast<JPH::uint32>(i), static_cast<JPH::uint32>(i2), static_cast<JPH::uint32>(i3)));
                sbss.mFaces.push_back(JPH::SoftBodySharedSettings::Face(static_cast<JPH::uint32>(i2), static_cast<JPH::uint32>(i4), static_cast<JPH::uint32>(i3)));
            }
            sbss.CalculateEdgeLengths();
            sbss.CalculateBendConstraintConstants();
            sbss.CalculateVolumeConstraintVolumes();
            sbss.Optimize(); // builds mUpdateGroups; without this ParallelApplyConstraints asserts num_groups > 0
            JPH::SoftBodyCreationSettings sbcs(new JPH::SoftBodySharedSettings(sbss), JPH::Vec3(0,3,0), JPH::Quat::sIdentity(), LAYER_MOVING);
            JPH::Body *body = system.GetBodyInterface().CreateSoftBody(sbcs);
            if (body) { system.GetBodyInterface().AddBody(body->GetID(), JPH::EActivation::Activate); }
        }
    }
}

const std::vector<PVConstraintPair> &SceneConstraintPairs() { return g_constraints; }
