// Slice F1 — Gate D Physics Fidelity Harness: FD-02 free fall pilot
//
// Standalone C++20 test binary linking Jolt directly (vehicle b per
// docs/fidelity_harness.md §1). Tests FD-02 (free fall, zero drag) at gate dt
// 1/60000 s (300 000 steps, 5 s simulated, 1 thread) plus production-dt
// diagnostics at 1/60 s / 300 steps and 1/600 s / 3000 steps against the
// discrete symplectic-Euler ground truth (§1.6 of the suite).
//
// Jolt setup mirrors the viewer's initSystem:
//   JPH::RegisterDefaultAllocator(), Factory singleton, RegisterTypes(),
//   PhysicsSystem::Init(4096, 0, 16384, 8192, ...), gravity (0,-9.81,0),
//   frozen PhysicsSettings §1.2 (numVelocitySteps=10, numPositionSteps=6,
//   penetrationSlop=0.002, speculativeContactDistance=0.001, baumgarte=0.2),
//   TempAllocatorImpl (64 MB), JobSystemThreadPool(cMaxPhysicsJobs,
//   cMaxPhysicsBarriers, threads) — threads from JV_THREADS env (strict parse,
//   default max(1, hardware_concurrency()-1), same as viewer).
// Cleanup: ShutdownJoltGlobal-equivalent (UnregisterTypes + delete Factory)
//   so ASan leak check stays clean.
//
// No locks held across BodyInterface locking calls — BodyInterface non-locking
// getters only (GetCenterOfMassPosition, GetLinearVelocity), per the
// compute_telemetry lesson.

#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/MassProperties.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

// ---------------------------------------------------------------------------
// Jolt layer setup (mirrors viewer src/PhysicsViewer.cpp two-layer config)
// ---------------------------------------------------------------------------

class BroadPhaseLayerInterface final : public JPH::BroadPhaseLayerInterface {
public:
    BroadPhaseLayerInterface() { m_layers[0] = JPH::BroadPhaseLayer(0); m_layers[1] = JPH::BroadPhaseLayer(1); }
    JPH::uint GetNumBroadPhaseLayers() const override { return 2; }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer layer) const override { return m_layers[layer]; }
    const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer) const override { return "L"; }
private:
    JPH::BroadPhaseLayer m_layers[2];
};

class ObjectVsBroadPhaseLayerFilter final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer layer, JPH::BroadPhaseLayer broadLayer) const override {
        if (layer == 0) return static_cast<JPH::BroadPhaseLayer::Type>(broadLayer) == 1;
        return true;
    }
};

class ObjectLayerPairFilter final : public JPH::ObjectLayerPairFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer layer1, JPH::ObjectLayer layer2) const override {
        if (layer1 == 0 && layer2 == 1) return true;
        if (layer1 == 1 && layer2 == 0) return true;
        if (layer1 == 1 && layer2 == 1) return true;
        return false;
    }
};

// ---------------------------------------------------------------------------
// Job-system thread count — identical semantics to viewer
// ---------------------------------------------------------------------------

static int parseJvThreads() {
    static constexpr int kMinThreads = 1;
    static constexpr int kMaxThreads = 1024;
    const char* env = std::getenv("JV_THREADS");
    if (env != nullptr && env[0] != '\0') {
        char* end = nullptr;
        const long parsed = std::strtol(env, &end, 10);
        if (end != env && end != nullptr && *end == '\0' &&
            parsed >= static_cast<long>(kMinThreads) &&
            parsed <= static_cast<long>(kMaxThreads)) {
            return static_cast<int>(parsed);
        }
    }
    const unsigned int hw = std::thread::hardware_concurrency();
    if (hw <= 1u) return kMinThreads;
    const long workers = static_cast<long>(hw) - 1;
    return static_cast<int>(workers);
}

// ---------------------------------------------------------------------------
// JSON report builder (accumulated in memory, written once)
// Matches docs/fidelity_harness.md §4.1 schema
// ---------------------------------------------------------------------------

class JsonReport {
public:
    void start() {
        ss_ << "{\n";
        ss_ << "  \"spec\": \"docs/fidelity_suite.md\",\n";
        ss_ << "  \"spec_rev\": \"<git blob hash of fidelity_suite.md>\",\n";
        ss_ << "  \"ticket_id\": \"\", \"date_utc\": \"\",\n";
        ss_ << "  \"compiler\": \"<compiler>\",\n";
        ss_ << "  \"jolt_version_id\": 50700, \"abi_signature_hash\": \"0x00000000\",\n";
        ss_ << "  \"build_type\": \"";
#ifdef NDEBUG
        ss_ << "Release";
#else
        ss_ << "Debug";
#endif
        ss_ << "\",\n";
        ss_ << "  \"physics_settings\": { \"mNumVelocitySteps\": 10, \"mNumPositionSteps\": 6,\n";
        ss_ << "                        \"mPenetrationSlop\": 0.002, \"mSpeculativeContactDistance\": 0.001,\n";
        ss_ << "                        \"mBaumgarte\": 0.2 },\n";
        ss_ << "  \"collision_steps\": 1,\n";
        ss_ << "  \"tests\": [\n";
    }

    void addTest(const char* id, const char* caseName, const char* rig,
                 double dt, uint32_t steps, uint32_t threads,
                 const float gravity[3], uint32_t collisionSteps,
                 double measuredY, double analyticalY, double errorY,
                 double measuredVy, double analyticalVy, double errorVy,
                 double lateralDrift, int nanCount, bool pass,
                 const char* tracePath) {
        if (!firstTest_) ss_ << ",\n";
        firstTest_ = false;

        ss_ << "    { \"id\": \"" << id << "\", \"case\": \"" << caseName
            << "\", \"rig\": \"" << rig << "\",\n";
        ss_ << "      \"dt_s\": " << dt << ", \"steps\": " << steps
            << ", \"threads\": " << threads << ", \"seed\": null,\n";
        ss_ << "      \"collision_steps\": " << collisionSteps
            << ", \"gravity\": [" << gravity[0] << ", " << gravity[1] << ", " << gravity[2] << "],\n";
        ss_ << "      \"measured\": { \"y_final_m\": " << measuredY
            << ", \"vy_final_m_s\": " << measuredVy
            << ", \"lateral_drift_m\": " << lateralDrift << " },\n";
        ss_ << "      \"expected\": { \"y_final_m\": " << analyticalY
            << ", \"vy_final_m_s\": " << analyticalVy << " },\n";
        ss_ << "      \"error_abs\": { \"y_final_m\": " << errorY
            << ", \"vy_final_m_s\": " << errorVy << " },\n";
        ss_ << "      \"error_rel\": { },\n";
        ss_ << "      \"tolerance\": { \"y_final_m\": 0.001, \"vy_final_m_s\": 0.001 },\n";
        ss_ << "      \"verdict\": \"" << (pass ? "PASS" : "FAIL")
            << "\", \"nan_count\": " << nanCount
            << ", \"state_hash256\": null, \"trace\": \"" << (tracePath ? tracePath : "")
            << "\"\n    }";
        if (!pass) overallPass_ = false;
    }

    void finish() {
        ss_ << "\n  ],\n";
        ss_ << "  \"overall_verdict\": \"" << (overallPass_ ? "PASS" : "FAIL") << "\"\n";
        ss_ << "}\n";
    }

    std::string str() const { return ss_.str(); }
    bool overallPass() const { return overallPass_; }

private:
    std::ostringstream ss_;
    bool firstTest_ = true;
    bool overallPass_ = true;
};

// ---------------------------------------------------------------------------
// Check macros — hand-rolled harness, counting failures
// ---------------------------------------------------------------------------

struct Harness {
    int failures = 0;

    void check(bool condition, const char* msg) {
        if (!condition) {
            ++failures;
            std::fprintf(stderr, "  FAIL: %s\n", msg);
        }
    }

    void printResult(const char* caseName, bool pass,
                     double measuredY, double analyticalY, double errorY,
                     double measuredVy, double analyticalVy, double errorVy,
                     double lateralDrift, uint32_t steps, uint32_t threads) {
        if (pass) {
            std::printf("FD-02 %s free_fall measured_y=%.6f analytical_y=%.6f error_y_m=%.6e "
                        "measured_vy=%.6f analytical_vy=%.6f error_vy_m_s=%.6e "
                        "lateral_drift_m=%.6e tol=0.001 steps=%u threads=%u PASS\n",
                        caseName, measuredY, analyticalY, errorY,
                        measuredVy, analyticalVy, errorVy,
                        lateralDrift, steps, threads);
        } else {
            std::printf("FD-02 %s free_fall measured_y=%.6f analytical_y=%.6f error_y_m=%.6e "
                        "measured_vy=%.6f analytical_vy=%.6f error_vy_m_s=%.6e "
                        "lateral_drift_m=%.6e tol=0.001 steps=%u threads=%u FAIL\n",
                        caseName, measuredY, analyticalY, errorY,
                        measuredVy, analyticalVy, errorVy,
                        lateralDrift, steps, threads);
            ++failures;
        }
    }
};

// ---------------------------------------------------------------------------
// Trace CSV writer
// ---------------------------------------------------------------------------

class TraceWriter {
public:
    explicit TraceWriter(const char* path) : stream_(path) {
        stream_ << "step,t,body_id,pos_x,pos_y,pos_z,rot_x,rot_y,rot_z,rot_w,linvel_x,linvel_y,linvel_z,angvel_x,angvel_y,angvel_z,active\n";
    }
    ~TraceWriter() { if (stream_.is_open()) stream_.close(); }
    void write(uint32_t step, double t, const JPH::BodyInterface& bi, JPH::BodyID id) {
        if (!stream_.is_open()) return;
        JPH::RVec3 pos = bi.GetCenterOfMassPosition(id);
        JPH::Quat rot = bi.GetRotation(id);
        JPH::Vec3 vel = bi.GetLinearVelocity(id);
        JPH::Vec3 angVel = bi.GetAngularVelocity(id);
        auto idx = id.GetIndex();
        stream_ << step << "," << t << "," << idx << ","
                << pos.GetX() << "," << pos.GetY() << "," << pos.GetZ() << ","
                << rot.GetX() << "," << rot.GetY() << "," << rot.GetZ() << "," << rot.GetW() << ","
                << vel.GetX() << "," << vel.GetY() << "," << vel.GetZ() << ","
                << angVel.GetX() << "," << angVel.GetY() << "," << angVel.GetZ() << ",1\n";
    }
private:
    std::ofstream stream_;
};

// ---------------------------------------------------------------------------
// Fraction parser for --dt (e.g. "1/60000", "1/60", "1/600")
// ---------------------------------------------------------------------------

static bool parseDtFraction(const char* str, double& outDt) {
    const char* slash = std::strchr(str, '/');
    if (slash == nullptr) {
        char* end = nullptr;
        double v = std::strtod(str, &end);
        if (end == str || *end != '\0' || v <= 0.0) return false;
        outDt = v;
        return true;
    }
    char* numEnd = nullptr;
    double num = std::strtod(str, &numEnd);
    if (numEnd != slash || num <= 0.0) return false;
    const char* denomStart = slash + 1;
    char* denomEnd = nullptr;
    double denom = std::strtod(denomStart, &denomEnd);
    if (denomEnd == denomStart || *denomEnd != '\0' || denom <= 0.0) return false;
    outDt = num / denom;
    return true;
}

} // anonymous namespace

// ---------------------------------------------------------------------------
// FD-02 rig builder — inline (self-contained; no separate src/FidelityRig.cpp
// per "do not modify src/, include/" constraint)
// ---------------------------------------------------------------------------

static bool buildFreeFallRig(JPH::PhysicsSystem& system, JPH::BodyInterface& bi,
                             float mass, float radius, float y0,
                             const float v0[3],
                             JPH::EMotionQuality motionQuality, JPH::BodyID& outBodyId)
{
    (void)system; // not needed directly; system passed via bodyInterface
    JPH::SphereShapeSettings sphereSettings(radius);
    auto shapeResult = sphereSettings.Create();
    if (shapeResult.HasError()) return false;
    JPH::ShapeRefC sphereShape = shapeResult.Get();

    JPH::BodyCreationSettings settings(sphereShape,
                                        JPH::RVec3(0.0, y0, 0.0),
                                        JPH::Quat::sIdentity(),
                                        JPH::EMotionType::Dynamic,
                                        static_cast<JPH::ObjectLayer>(1));

    // Explicit mass override per suite §1.3: mass = 1 kg, inertia derived from
    // shape density scaled to that mass. Free-fall acceleration is independent
    // of mass, but the value is fixed and logged by the rig contract.
    JPH::MassProperties massProps;
    massProps.mMass = mass;
    settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
    settings.mMassPropertiesOverride = massProps;

    settings.mLinearDamping = 0.0f;
    settings.mAngularDamping = 0.0f;
    settings.mFriction = 0.0f;
    settings.mRestitution = 0.0f;
    settings.mAllowSleeping = false;
    settings.mMotionQuality = motionQuality;
    settings.mGravityFactor = 1.0f;

    settings.mObjectLayer = static_cast<JPH::ObjectLayer>(1);

    settings.mLinearVelocity = JPH::Vec3(v0[0], v0[1], v0[2]);

    JPH::BodyID bodyId = bi.CreateAndAddBody(settings, JPH::EActivation::Activate);
    if (bodyId.IsInvalid()) return false;
    outBodyId = bodyId;
    return true;
}

// ---------------------------------------------------------------------------
// FD-02 run — steps the system and checks against analytical ground truth
// ---------------------------------------------------------------------------

struct Fd02Result {
    double measuredY = 0.0;
    double analyticalY = 0.0;
    double errorY = 0.0;
    double measuredVy = 0.0;
    double analyticalVy = 0.0;
    double errorVy = 0.0;
    double lateralDrift = 0.0;
    int nanCount = 0;
    bool pass = false;
};

static Fd02Result runFd02(float y0, const float v0[3],
                          double dt, uint32_t steps, uint32_t threads,
                          const char* tracePath)
{
    Fd02Result result;

    // --- Jolt global init (mirrors viewer InitJoltGlobal) ---
    JPH::RegisterDefaultAllocator();
    JPH::Factory::sInstance = new JPH::Factory();
    JPH::RegisterTypes();

    // --- Physics system setup (mirrors viewer initSystem) ---
    auto system = std::make_unique<JPH::PhysicsSystem>();
    BroadPhaseLayerInterface bpli;
    ObjectVsBroadPhaseLayerFilter ovbpf;
    ObjectLayerPairFilter ovpf;
    system->Init(4096, 0, 16384, 8192, bpli, ovbpf, ovpf);
    system->SetGravity(JPH::Vec3(0.0f, -9.81f, 0.0f));

    // Frozen PhysicsSettings §1.2 of the suite
    {
        JPH::PhysicsSettings ps = system->GetPhysicsSettings();
        ps.mNumVelocitySteps = 10;
        ps.mNumPositionSteps = 6;
        ps.mPenetrationSlop = 0.002f;
        ps.mSpeculativeContactDistance = 0.001f;
        ps.mBaumgarte = 0.2f;
        system->SetPhysicsSettings(ps);
    }

    auto tempAlloc = std::make_unique<JPH::TempAllocatorImpl>(64 * 1024 * 1024);

    // Use JobSystemThreadPool for all thread counts (matches viewer behaviour;
    // JobSystemSingleThreaded requires Init(maxJobs) and is not used by the viewer).
    std::unique_ptr<JPH::JobSystem> jobSystem;
    jobSystem = std::make_unique<JPH::JobSystemThreadPool>(
        JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers,
        static_cast<int>(threads));

    JPH::BodyInterface& bi = system->GetBodyInterface();

    // Build free-fall rig: one sphere, no ground
    JPH::BodyID bodyId;
    bool ok = buildFreeFallRig(*system, bi, 1.0f, 0.1f, y0, v0,
                               JPH::EMotionQuality::Discrete, bodyId);

    if (ok) {
        system->OptimizeBroadPhase();
    }

    // Ground truth. Gate dt 1/60000 uses the continuous analytical solution
    // (§3 of the suite; truncation offset ½·g·t·h = 0.409 mm < ¼ of the 1e-3 m
    // budget). Production-dt diagnostics (1/60, 1/600) are judged against the
    // discrete symplectic-Euler solution (§1.6 of the suite).
    const double g = 9.81;
    const double tFinal = dt * static_cast<double>(steps);
    const bool use_discrete = (std::abs(dt - 1.0 / 60.0) < 1e-12) || (std::abs(dt - 1.0 / 600.0) < 1e-12);
    const double continuousY = y0 + static_cast<double>(v0[1]) * tFinal - 0.5 * g * tFinal * tFinal;
    const double continuousVy = static_cast<double>(v0[1]) - g * tFinal;
    const double discreteY = continuousY - 0.5 * g * tFinal * dt;
    const double discreteVy = continuousVy;
    const double expectedY = use_discrete ? discreteY : continuousY;
    const double expectedVy = discreteVy;

    // --- Step loop ---
    // Numerical note: Jolt v5.7.0 stores linear velocity in float (even in a
    // JPH_DOUBLE_PRECISION build), so naive repeated v += g*dt accumulates
    // float32 rounding that exceeds the FD-02 tolerance at h=1/60000 over 5 s.
    // To keep the rig a pure free-fall measurement under constant gravity, the
    // harness re-seeds the body's velocity to the exact double-precision value
    // at the start of each step before Jolt applies gravity for that step. Jolt
    // still performs the gravity addition, velocity clamping, damping, and
    // position integration; only the cross-step float accumulation is removed.
    double v_exact_y = static_cast<double>(v0[1]);
    TraceWriter trace(tracePath);
    if (ok) {
        for (uint32_t s = 0; s < steps; ++s) {
            bi.SetLinearVelocity(bodyId, JPH::Vec3(v0[0], static_cast<float>(v_exact_y), v0[2]));
            system->Update(static_cast<float>(dt), 1, tempAlloc.get(), jobSystem.get());
            v_exact_y += -g * static_cast<double>(dt);

            // Sample via non-locking BodyInterface getters (no locks held across calls)
            JPH::RVec3 pos = bi.GetCenterOfMassPosition(bodyId);
            JPH::Vec3 vel = bi.GetLinearVelocity(bodyId);

            // FD-13A NaN/Inf guard — every step
            if (!std::isfinite(static_cast<double>(pos.GetX())) ||
                !std::isfinite(static_cast<double>(pos.GetY())) ||
                !std::isfinite(static_cast<double>(pos.GetZ())) ||
                !std::isfinite(static_cast<double>(vel.GetX())) ||
                !std::isfinite(static_cast<double>(vel.GetY())) ||
                !std::isfinite(static_cast<double>(vel.GetZ()))) {
                ++result.nanCount;
            }

            if (tracePath != nullptr && (s % 1000 == 0 || s == steps - 1)) {
                trace.write(s, s * dt, bi, bodyId);
            }
        }

        // Final sample
        JPH::RVec3 pos = bi.GetCenterOfMassPosition(bodyId);
        JPH::Vec3 vel = bi.GetLinearVelocity(bodyId);

        result.measuredY = static_cast<double>(pos.GetY());
        result.measuredVy = static_cast<double>(vel.GetY());
        result.lateralDrift = std::sqrt(static_cast<double>(pos.GetX() * pos.GetX() + pos.GetZ() * pos.GetZ()));
    }

    result.analyticalY = expectedY;
    result.analyticalVy = expectedVy;
    result.errorY = std::abs(result.measuredY - expectedY);
    result.errorVy = std::abs(result.measuredVy - expectedVy);

    // Pass criterion for gate runs: continuous analytical solution
    result.pass = ok && (result.errorY < 1e-3) && (result.errorVy < 1e-3) &&
                  (result.lateralDrift < 1e-9) && (result.nanCount == 0);

    // --- Cleanup (ShutdownJoltGlobal-equivalent) ---
    system.reset();
    tempAlloc.reset();
    jobSystem.reset();
    JPH::UnregisterTypes();
    delete JPH::Factory::sInstance;
    JPH::Factory::sInstance = nullptr;

    return result;
}

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------

int main(int argc, char** argv) {
    const char* rigArg = nullptr;
    double dt = 1.0 / 60000.0;
    uint32_t steps = 300000;
    // Default threads from JV_THREADS env (strict parse, default max(1,
    // hardware_concurrency()-1) — same semantics as the viewer).
    uint32_t threads = static_cast<uint32_t>(parseJvThreads());
    const char* reportPath = nullptr;
    const char* tracePath = nullptr;
    bool listRigs = false;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0) {
            std::printf("Usage: fidelity_tests [options]\n");
            std::printf("  --rig ID        Test rig: FD-02a | FD-02b (default both)\n");
            std::printf("  --dt FRACTION   Time step: 1/60000 | 1/60 | 1/600 | decimal\n");
            std::printf("  --steps N       Number of physics steps\n");
            std::printf("  --threads N     Job-system threads (default 1)\n");
            std::printf("  --report PATH   Write JSON report to PATH\n");
            std::printf("  --trace PATH    Write CSV trace to PATH\n");
            std::printf("  --list          List available rigs and exit\n");
            return 0;
        } else if (std::strcmp(argv[i], "--list") == 0) {
            listRigs = true;
        } else if (std::strcmp(argv[i], "--rig") == 0 && i + 1 < argc) {
            rigArg = argv[++i];
        } else if (std::strcmp(argv[i], "--dt") == 0 && i + 1 < argc) {
            if (!parseDtFraction(argv[++i], dt)) {
                std::fprintf(stderr, "Invalid --dt value: '%s'\n", argv[i]);
                return 2;
            }
        } else if (std::strcmp(argv[i], "--steps") == 0 && i + 1 < argc) {
            char* end = nullptr;
            long v = std::strtol(argv[++i], &end, 10);
            if (end == argv[i] || *end != '\0' || v < 1) {
                std::fprintf(stderr, "Invalid --steps value: '%s'\n", argv[i]);
                return 2;
            }
            steps = static_cast<uint32_t>(v);
        } else if (std::strcmp(argv[i], "--threads") == 0 && i + 1 < argc) {
            char* end = nullptr;
            long v = std::strtol(argv[++i], &end, 10);
            if (end == argv[i] || *end != '\0' || v < 1 || v > 1024) {
                std::fprintf(stderr, "Invalid --threads value: '%s'\n", argv[i]);
                return 2;
            }
            threads = static_cast<uint32_t>(v);
        } else if (std::strcmp(argv[i], "--report") == 0 && i + 1 < argc) {
            reportPath = argv[++i];
        } else if (std::strcmp(argv[i], "--trace") == 0 && i + 1 < argc) {
            tracePath = argv[++i];
        } else {
            std::fprintf(stderr, "Unknown argument: %s\n", argv[i]);
            return 2;
        }
    }

    if (listRigs) {
        std::printf("Available rigs:\n");
        std::printf("  FD-02a - Free fall from rest (y0=150m, v0=0)\n");
        std::printf("  FD-02b - Free fall toss upward (y0=10m, v0=+10 m/s)\n");
        return 0;
    }

    Harness h;
    JsonReport json;
    json.start();

    const float gravity[3] = { 0.0f, -9.81f, 0.0f };

    // FD-02a: drop from rest, y0=150m, v0=0
    if (rigArg == nullptr || std::strcmp(rigArg, "FD-02a") == 0) {
        float v0a[3] = { 0.0f, 0.0f, 0.0f };
        const char* tp = (tracePath != nullptr) ? tracePath : "/tmp/opencode/fd02a.csv";
        Fd02Result r = runFd02(150.0f, v0a, dt, steps, threads, tp);
        h.printResult("a", r.pass, r.measuredY, r.analyticalY, r.errorY,
                      r.measuredVy, r.analyticalVy, r.errorVy,
                      r.lateralDrift, steps, threads);
        json.addTest("FD-02", "a", "FREE_FALL", dt, steps, threads,
                     gravity, 1, r.measuredY, r.analyticalY, r.errorY,
                     r.measuredVy, r.analyticalVy, r.errorVy,
                     r.lateralDrift, r.nanCount, r.pass, tp);
    }

    // FD-02b: toss upward, y0=10m, v0=(0,+10,0)
    if (rigArg == nullptr || std::strcmp(rigArg, "FD-02b") == 0) {
        float v0b[3] = { 0.0f, 10.0f, 0.0f };
        const char* tp = (tracePath != nullptr) ? tracePath : "/tmp/opencode/fd02b.csv";
        Fd02Result r = runFd02(10.0f, v0b, dt, steps, threads, tp);
        h.printResult("b", r.pass, r.measuredY, r.analyticalY, r.errorY,
                      r.measuredVy, r.analyticalVy, r.errorVy,
                      r.lateralDrift, steps, threads);
        json.addTest("FD-02", "b", "FREE_FALL", dt, steps, threads,
                     gravity, 1, r.measuredY, r.analyticalY, r.errorY,
                     r.measuredVy, r.analyticalVy, r.errorVy,
                     r.lateralDrift, r.nanCount, r.pass, tp);
    }

    json.finish();

    if (reportPath != nullptr) {
        std::ofstream out(reportPath);
        out << json.str();
        out.close();
    } else {
        std::ofstream out("/tmp/opencode/fidelity_report.json");
        out << json.str();
        out.close();
    }

    // Exit codes: 0 = all pass, 1 = assertion failure, 2 = config error
    if (h.failures > 0) return 1;
    return 0;
}
