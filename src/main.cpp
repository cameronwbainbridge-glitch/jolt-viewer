#include "PhysicsViewer/PhysicsViewer.h"
#include "PhysicsViewer/Scenes.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <vector>

static void printHelp(const char *prog) {
    std::printf("Usage: %s [options]\n", prog);
    std::printf("  --help            Show this help and exit\n");
    std::printf("  --list-scenes     List available scenes and exit\n");
    std::printf("  --headless        Run without a window (headless mode)\n");
    std::printf("  --frames N        Number of frames to run (default: 1)\n");
    std::printf("  --steps N         Number of physics steps per frame (default: 1, N>=1)\n");
    std::printf("  --dump-frame PATH Dump the final rendered frame to PATH (canonical)\n");
    std::printf("  --dump-png PATH   Dump a PNG frame to PATH (deprecated alias)\n");
    std::printf("  --hash-state      Print canonical SHA-256 state hash after the run (requires --headless)\n");
    std::printf("  --benchmark       Measure step/frame latency and print a BENCH line (requires --headless; 10 warm-up steps discarded)\n");
    std::printf("  --step-offset N   Logical step offset added to executed steps for --hash-state (default 0)\n");
    std::printf("  --threads N       Job-system worker threads (N in [1,1024]; overrides JV_THREADS; default max(1, hardware_concurrency()-1))\n");
    std::printf("  --save-state PATH Save the final simulation state to PATH as JVSR (requires --headless)\n");
    std::printf("  --load-state PATH Load simulation state from PATH before stepping (requires --headless)\n");
    std::printf("  --scene NAME      Scene to load (name or index)\n");
    std::printf("  --width W         Render width (default 1280)\n");
    std::printf("  --height H        Render height (default 720)\n");
}

static int sceneIndexFromArg(const char *arg) {
    // try index
    char *end = nullptr;
    long v = std::strtol(arg, &end, 10);
    if (end && *end == '\0' && v >= 0 && v < static_cast<long>(SceneInfoCount())) {
        return static_cast<int>(v);
    }
    for (uint32_t i = 0; i < SceneInfoCount(); ++i) {
        const PVSceneInfo *infos = SceneInfos();
        if (infos[i].name && std::strcmp(infos[i].name, arg) == 0) return static_cast<int>(i);
    }
    return -1;
}

// Parse a base-10 integer that must satisfy value >= 1 and fit in int.
// Rejects empty input, non-numeric suffixes, non-positive values, and overflow.
static bool parsePositiveInt(const char *arg, int *out) {
    char *end = nullptr;
    const long v = std::strtol(arg, &end, 10);
    if (end == arg || *end != '\0') return false;
    if (v < 1 || v > static_cast<long>(std::numeric_limits<int>::max())) return false;
    *out = static_cast<int>(v);
    return true;
}

// Parse a base-10 unsigned 64-bit integer (used for --step-offset).
// Rejects empty input, non-numeric characters, trailing garbage, and overflow
// (value > UINT64_MAX). Zero is accepted; the default step offset is 0.
static bool parseUint64(const char *arg, std::uint64_t *out) {
    if (arg == nullptr || *arg == '\0') return false;
    std::uint64_t value = 0;
    const std::uint64_t maxVal = std::numeric_limits<std::uint64_t>::max();
    for (const char *p = arg; *p != '\0'; ++p) {
        if (*p < '0' || *p > '9') return false;
        const std::uint64_t digit = static_cast<std::uint64_t>(*p - '0');
        // Reject if value * 10 + digit would overflow uint64_t.
        if (value > (maxVal - digit) / 10) return false;
        value = value * 10 + digit;
    }
    *out = value;
    return true;
}

namespace {

// Self-contained SHA-256 (FIPS 180-4), no external dependencies.
// Verified against the known vector SHA256("abc") =
// ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad
// (checked out-of-tree during Slice 4 verification; no test is shipped).
class Sha256 {
  public:
    Sha256()
        : state_{0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au, 0x510e527fu, 0x9b05688cu,
                 0x1f83d9abu, 0x5be0cd19u},
          buffer_{},
          bufferLen_(0),
          totalLen_(0) {}

    void update(const std::uint8_t *data, std::size_t len) {
        if (len == 0) return;
        totalLen_ += static_cast<std::uint64_t>(len);
        std::size_t offset = 0;
        while (offset < len) {
            const std::size_t space = buffer_.size() - bufferLen_;
            std::size_t take = len - offset;
            if (take > space) take = space;
            std::memcpy(buffer_.data() + bufferLen_, data + offset, take);
            bufferLen_ += take;
            offset += take;
            if (bufferLen_ == buffer_.size()) {
                processBlock(buffer_.data());
                bufferLen_ = 0;
            }
        }
    }

    void finish(std::uint8_t *out) {
        const std::uint64_t bitLen = totalLen_ * 8u;
        const std::uint8_t padByte = 0x80u;
        update(&padByte, 1);
        const std::uint8_t zeroByte = 0;
        while (bufferLen_ != 56) update(&zeroByte, 1);
        std::array<std::uint8_t, 8> lenBytes{};
        for (int i = 0; i < 8; ++i) {
            const unsigned int shift = 56u - (static_cast<unsigned int>(i) * 8u);
            lenBytes[static_cast<std::size_t>(i)] =
                static_cast<std::uint8_t>((bitLen >> shift) & 0xffu);
        }
        update(lenBytes.data(), lenBytes.size());
        for (int i = 0; i < 8; ++i) {
            const std::uint32_t word = state_[static_cast<std::size_t>(i)];
            out[i * 4 + 0] = static_cast<std::uint8_t>(word >> 24);
            out[i * 4 + 1] = static_cast<std::uint8_t>(word >> 16);
            out[i * 4 + 2] = static_cast<std::uint8_t>(word >> 8);
            out[i * 4 + 3] = static_cast<std::uint8_t>(word);
        }
    }

  private:
    static std::uint32_t rotateRight(std::uint32_t value, unsigned int bits) {
        return (value >> bits) | (value << (32u - bits));
    }

    void processBlock(const std::uint8_t *block) {
        static constexpr std::array<std::uint32_t, 64> kRoundConstants{
            0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u,
            0x923f82a4u, 0xab1c5ed5u, 0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u,
            0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u, 0xe49b69c1u, 0xefbe4786u,
            0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
            0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u,
            0x06ca6351u, 0x14292967u, 0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u,
            0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u, 0xa2bfe8a1u, 0xa81a664bu,
            0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
            0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au,
            0x5b9cca4fu, 0x682e6ff3u, 0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u,
            0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u};
        std::array<std::uint32_t, 64> w{};
        for (int t = 0; t < 16; ++t) {
            const std::size_t base = static_cast<std::size_t>(t) * 4u;
            w[static_cast<std::size_t>(t)] =
                (static_cast<std::uint32_t>(block[base + 0]) << 24) |
                (static_cast<std::uint32_t>(block[base + 1]) << 16) |
                (static_cast<std::uint32_t>(block[base + 2]) << 8) |
                (static_cast<std::uint32_t>(block[base + 3]));
        }
        for (int t = 16; t < 64; ++t) {
            const std::size_t ti = static_cast<std::size_t>(t);
            const std::uint32_t s0 = rotateRight(w[ti - 15], 7) ^ rotateRight(w[ti - 15], 18) ^
                                     (w[ti - 15] >> 3);
            const std::uint32_t s1 = rotateRight(w[ti - 2], 17) ^ rotateRight(w[ti - 2], 19) ^
                                     (w[ti - 2] >> 10);
            w[ti] = w[ti - 16] + s0 + w[ti - 7] + s1;
        }
        std::uint32_t a = state_[0];
        std::uint32_t b = state_[1];
        std::uint32_t c = state_[2];
        std::uint32_t d = state_[3];
        std::uint32_t e = state_[4];
        std::uint32_t f = state_[5];
        std::uint32_t g = state_[6];
        std::uint32_t hh = state_[7];
        for (int t = 0; t < 64; ++t) {
            const std::size_t ti = static_cast<std::size_t>(t);
            const std::uint32_t s1 = rotateRight(e, 6) ^ rotateRight(e, 11) ^ rotateRight(e, 25);
            const std::uint32_t ch = (e & f) ^ (~e & g);
            const std::uint32_t temp1 = hh + s1 + ch + kRoundConstants[ti] + w[ti];
            const std::uint32_t s0 = rotateRight(a, 2) ^ rotateRight(a, 13) ^ rotateRight(a, 22);
            const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const std::uint32_t temp2 = s0 + maj;
            hh = g;
            g = f;
            f = e;
            e = d + temp1;
            d = c;
            c = b;
            b = a;
            a = temp1 + temp2;
        }
        state_[0] += a;
        state_[1] += b;
        state_[2] += c;
        state_[3] += d;
        state_[4] += e;
        state_[5] += f;
        state_[6] += g;
        state_[7] += hh;
    }

    std::array<std::uint32_t, 8> state_{};
    std::array<std::uint8_t, 64> buffer_{};
    std::size_t bufferLen_ = 0;
    std::uint64_t totalLen_ = 0;
};

void feedU32LE(Sha256 &hasher, std::uint32_t value) {
    std::array<std::uint8_t, 4> bytes{};
    for (int i = 0; i < 4; ++i) {
        const unsigned int shift = static_cast<unsigned int>(i) * 8u;
        bytes[static_cast<std::size_t>(i)] = static_cast<std::uint8_t>((value >> shift) & 0xffu);
    }
    hasher.update(bytes.data(), bytes.size());
}

void feedU64LE(Sha256 &hasher, std::uint64_t value) {
    std::array<std::uint8_t, 8> bytes{};
    for (int i = 0; i < 8; ++i) {
        const unsigned int shift = static_cast<unsigned int>(i) * 8u;
        bytes[static_cast<std::size_t>(i)] = static_cast<std::uint8_t>((value >> shift) & 0xffu);
    }
    hasher.update(bytes.data(), bytes.size());
}

void feedF32(Sha256 &hasher, float value) {
    std::uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    feedU32LE(hasher, bits);
}

void feedF64(Sha256 &hasher, double value) {
    std::uint64_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    feedU64LE(hasher, bits);
}

// Canonical state hash, docs/headless_cli.md section 1.3 (authoritative
// table), little-endian, no padding:
//   offset 0     : step_count   uint64_t  (logical steps = step offset + steps executed this process)
//   offset 8     : fixed_dt     double   (1.0/60.0, IEEE-754 binary64 LE)
//   offset 16    : scene_name_len uint32_t (byte length of the scene name)
//   offset 20    : scene_name   char[]   (ASCII, not NUL-terminated)
//   offset 20+L  : body_count   uint32_t (number of body records hashed)
//   per body, sorted by BodyID index ascending:
//     body_id          uint32_t  (4)
//     position         3xfloat   (12)  COM xyz (m), binary32 LE
//     rotation         4xfloat   (16)  quaternion xyzw (dimensionless), binary32 LE
//     linear_velocity  3xfloat   (12)  xyz (m/s), binary32 LE
//     angular_velocity 3xfloat   (12)  xyz (rad/s), binary32 LE
//     active           uint8_t   (1)   1 = awake/active, 0 = sleeping
// Only canonical field bytes are hashed; PVBodyState struct padding is never
// hashed. With 0 bodies only the header fields are hashed (body_count = 0).
// The table has exactly one active uint8 per body (no separate sleeping byte).
// Returns false on allocation or body-query failure (caller exits 5).
bool computeStateHash(PVViewer *viewer, std::uint64_t stepCount, const char *sceneName,
                      char outHex[65]) {
    if (!viewer || !sceneName || !outHex) return false;
    const std::uint32_t bodyCount = pv_get_body_count(viewer);
    std::vector<PVBodyState> bodies;
    try {
        bodies.resize(bodyCount);
    } catch (...) {
        return false;
    }
    std::uint32_t written = 0;
    if (bodyCount > 0) {
        written = pv_get_body_state(viewer, bodies.data(), static_cast<std::uint32_t>(bodies.size()));
        if (written == 0) return false;
    }
    Sha256 hasher;
    feedU64LE(hasher, stepCount);
    feedF64(hasher, 1.0 / 60.0);
    const std::size_t sceneLen = std::strlen(sceneName);
    feedU32LE(hasher, static_cast<std::uint32_t>(sceneLen));
    for (std::size_t i = 0; i < sceneLen; ++i) {
        const std::uint8_t byte = static_cast<std::uint8_t>(sceneName[i]);
        hasher.update(&byte, 1);
    }
    // body_count per docs/headless_cli.md section 1.3 table (offset 20 + L).
    feedU32LE(hasher, written);
    for (std::uint32_t i = 0; i < written; ++i) {
        const PVBodyState &body = bodies[i];
        feedU32LE(hasher, body.id);
        feedF32(hasher, body.position.x);
        feedF32(hasher, body.position.y);
        feedF32(hasher, body.position.z);
        feedF32(hasher, body.rotation.x);
        feedF32(hasher, body.rotation.y);
        feedF32(hasher, body.rotation.z);
        feedF32(hasher, body.rotation.w);
        feedF32(hasher, body.linear_velocity.x);
        feedF32(hasher, body.linear_velocity.y);
        feedF32(hasher, body.linear_velocity.z);
        feedF32(hasher, body.angular_velocity.x);
        feedF32(hasher, body.angular_velocity.y);
        feedF32(hasher, body.angular_velocity.z);
        const std::uint8_t active = static_cast<std::uint8_t>(body.active != 0 ? 1 : 0);
        hasher.update(&active, 1);
    }
    std::array<std::uint8_t, 32> digest{};
    hasher.finish(digest.data());
    static constexpr char kHexDigits[] = "0123456789abcdef";
    for (int i = 0; i < 32; ++i) {
        const std::uint8_t byte = digest[static_cast<std::size_t>(i)];
        outHex[i * 2 + 0] = kHexDigits[(byte >> 4) & 0x0f];
        outHex[i * 2 + 1] = kHexDigits[byte & 0x0f];
    }
    outHex[64] = '\0';
    return true;
}

// Benchmark statistics (docs/headless_cli.md section 1.4). All helpers take a
// non-empty sample vector that has already been sorted ascending by the
// caller; sorting happens only after the timed loop has finished.
//   median: middle element for odd n, mean of the two middle elements for
//           even n (standard definition).
//   mean:   arithmetic mean of all samples.
//   p95:    nearest-rank method over the sorted sample, i.e. the element at
//           index ceil(0.95 * n) - 1 (docs/headless_cli.md section 1.4).
// Each returns false on an empty sample vector (caller exits 5).
bool benchmarkMedian(const std::vector<double> &sortedSamples, double *out) {
    if (out == nullptr || sortedSamples.empty()) return false;
    const std::size_t n = sortedSamples.size();
    const std::size_t mid = n / 2;
    if (n % 2u == 1u) {
        *out = sortedSamples[mid];
    } else {
        *out = (sortedSamples[mid - 1] + sortedSamples[mid]) / 2.0;
    }
    return true;
}

bool benchmarkMean(const std::vector<double> &samples, double *out) {
    if (out == nullptr || samples.empty()) return false;
    double sum = 0.0;
    for (double sample : samples) sum += sample;
    *out = sum / static_cast<double>(samples.size());
    return true;
}

bool benchmarkP95(const std::vector<double> &sortedSamples, double *out) {
    if (out == nullptr || sortedSamples.empty()) return false;
    const std::size_t n = sortedSamples.size();
    // rank = ceil(0.95 * n) = ceil(95 * n / 100), in integer arithmetic.
    std::size_t rank = (n * 95u + 99u) / 100u;
    if (rank < 1u) rank = 1u;
    if (rank > n) rank = n;
    *out = sortedSamples[rank - 1u];
    return true;
}

} // namespace

int main(int argc, char **argv) {
    bool headless = false;
    int frames = 1;
    int steps = 1;
    bool stepsGiven = false;
    const char *sceneArg = nullptr;
    const char *dumpPath = nullptr;
    bool dumpFrameGiven = false;
    bool dumpPngGiven = false;
    bool hashState = false;
    bool benchmark = false;
    std::uint64_t stepOffset = 0;
    bool stepOffsetGiven = false;
    int threads = 0;
    bool threadsGiven = false;
    const char *saveStatePath = nullptr;
    const char *loadStatePath = nullptr;
    int width = 1280, height = 720;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--help") == 0) {
            printHelp(argv[0]);
            return 0;
        } else if (std::strcmp(argv[i], "--list-scenes") == 0) {
            for (uint32_t s = 0; s < SceneInfoCount(); ++s) {
                const PVSceneInfo *infos = SceneInfos();
                std::printf("%u: %s - %s\n", s, infos[s].name, infos[s].description);
            }
            return 0;
        } else if (std::strcmp(argv[i], "--headless") == 0) {
            headless = true;
        } else if (std::strcmp(argv[i], "--frames") == 0) {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "Missing value for --frames\n");
                printHelp(argv[0]);
                return 1;
            }
            const char *val = argv[++i];
            if (!parsePositiveInt(val, &frames)) {
                std::fprintf(stderr, "Invalid value for --frames: '%s'\n", val);
                printHelp(argv[0]);
                return 1;
            }
        } else if (std::strcmp(argv[i], "--steps") == 0) {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "Missing value for --steps\n");
                printHelp(argv[0]);
                return 1;
            }
            const char *val = argv[++i];
            if (!parsePositiveInt(val, &steps)) {
                std::fprintf(stderr, "Invalid value for --steps: '%s'\n", val);
                printHelp(argv[0]);
                return 1;
            }
            stepsGiven = true;
        } else if (std::strcmp(argv[i], "--scene") == 0 && i + 1 < argc) {
            sceneArg = argv[++i];
        } else if (std::strcmp(argv[i], "--dump-frame") == 0) {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "Missing value for --dump-frame\n");
                printHelp(argv[0]);
                return 1;
            }
            const char *path = argv[++i];
            if (path[0] == '\0') {
                std::fprintf(stderr, "Invalid value for --dump-frame: ''\n");
                printHelp(argv[0]);
                return 1;
            }
            dumpPath = path;
            dumpFrameGiven = true;
        } else if (std::strcmp(argv[i], "--dump-png") == 0) {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "Missing value for --dump-png\n");
                printHelp(argv[0]);
                return 1;
            }
            const char *path = argv[++i];
            if (path[0] == '\0') {
                std::fprintf(stderr, "Invalid value for --dump-png: ''\n");
                printHelp(argv[0]);
                return 1;
            }
            dumpPath = path;
            dumpPngGiven = true;
        } else if (std::strcmp(argv[i], "--hash-state") == 0) {
            hashState = true;
        } else if (std::strcmp(argv[i], "--benchmark") == 0) {
            benchmark = true;
        } else if (std::strcmp(argv[i], "--step-offset") == 0) {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "Missing value for --step-offset\n");
                printHelp(argv[0]);
                return 1;
            }
            const char *val = argv[++i];
            if (!parseUint64(val, &stepOffset)) {
                std::fprintf(stderr, "Invalid value for --step-offset: '%s'\n", val);
                printHelp(argv[0]);
                return 1;
            }
            stepOffsetGiven = true;
        } else if (std::strcmp(argv[i], "--threads") == 0) {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "Missing value for --threads\n");
                printHelp(argv[0]);
                return 1;
            }
            const char *val = argv[++i];
            int threadsVal = 0;
            if (!parsePositiveInt(val, &threadsVal) || threadsVal > 1024) {
                std::fprintf(stderr, "Invalid value for --threads: '%s'\n", val);
                printHelp(argv[0]);
                return 1;
            }
            threads = threadsVal;
            threadsGiven = true;
        } else if (std::strcmp(argv[i], "--save-state") == 0) {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "Missing value for --save-state\n");
                printHelp(argv[0]);
                return 1;
            }
            const char *path = argv[++i];
            if (path[0] == '\0') {
                std::fprintf(stderr, "Invalid value for --save-state: ''\n");
                printHelp(argv[0]);
                return 1;
            }
            saveStatePath = path;
        } else if (std::strcmp(argv[i], "--load-state") == 0) {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "Missing value for --load-state\n");
                printHelp(argv[0]);
                return 1;
            }
            const char *path = argv[++i];
            if (path[0] == '\0') {
                std::fprintf(stderr, "Invalid value for --load-state: ''\n");
                printHelp(argv[0]);
                return 1;
            }
            loadStatePath = path;
        } else if (std::strcmp(argv[i], "--width") == 0 && i + 1 < argc) {
            width = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--height") == 0 && i + 1 < argc) {
            height = std::atoi(argv[++i]);
        } else {
            std::printf("Unknown argument: %s\n", argv[i]);
            printHelp(argv[0]);
            return 1;
        }
    }

    if (dumpFrameGiven && dumpPngGiven) {
        std::fprintf(stderr, "--dump-frame and --dump-png are aliases; specify only one\n");
        printHelp(argv[0]);
        return 1;
    }
    if (stepsGiven && !headless) {
        std::fprintf(stderr, "--steps requires --headless\n");
        printHelp(argv[0]);
        return 1;
    }
    // docs/headless_cli.md section 1: all new flags are headless-mode flags
    // unless stated otherwise; section 1.3/1.8 rule 6 explicitly require
    // --headless for --hash-state, and section 1.5 states no windowed
    // exception for --save-state/--load-state, so all three are headless-only.
    // --save-state and --load-state may be combined (section 1.5: restore at
    // step 0, run, save at the end), so that combination is not an error.
    if (hashState && !headless) {
        std::fprintf(stderr, "--hash-state requires --headless\n");
        printHelp(argv[0]);
        return 1;
    }
    // docs/headless_cli.md section 1, first paragraph: all new flags are
    // headless-mode flags unless stated otherwise, so --benchmark without
    // --headless is a usage error (exit 1), like --hash-state above.
    if (benchmark && !headless) {
        std::fprintf(stderr, "--benchmark requires --headless\n");
        printHelp(argv[0]);
        return 1;
    }
    // docs/headless_cli.md section 1: all new flags are headless-mode flags
    // unless stated otherwise. --step-offset only takes effect with
    // --hash-state (which itself requires --headless), so --step-offset given
    // without --hash-state is a usage error, exit 1.
    if (stepOffsetGiven && !hashState) {
        std::fprintf(stderr, "--step-offset requires --hash-state\n");
        printHelp(argv[0]);
        return 1;
    }
    if (saveStatePath && !headless) {
        std::fprintf(stderr, "--save-state requires --headless\n");
        printHelp(argv[0]);
        return 1;
    }
    if (loadStatePath && !headless) {
        std::fprintf(stderr, "--load-state requires --headless\n");
        printHelp(argv[0]);
        return 1;
    }
    // --threads / JV_THREADS plumbing (docs/headless_cli.md §1.6): an explicit
    // --threads beats any pre-existing JV_THREADS env var (setenv overwrite=1)
    // and takes effect BEFORE pv_create() so initSystem() reads it verbatim as
    // JobSystemThreadPool's numThreads argument. Allowed in both windowed and
    // headless modes — §1.8's authoritative conflict rules do not gate
    // --threads on --headless (unlike --steps/--hash-state/--save-state/-load),
    // and §1.6 states no such restriction either.
    if (threadsGiven) {
        char threadsBuf[32];
        std::snprintf(threadsBuf, sizeof(threadsBuf), "%d", threads);
        if (::setenv("JV_THREADS", threadsBuf, 1) != 0) {
            std::fprintf(stderr, "Failed to set JV_THREADS environment variable\n");
            return 1;
        }
    }

    // The viewer is consumed through the stable extern "C" ABI. The pv_* calls
    // return non-zero on success and 0 on failure (a boolean convention).
    PVViewer *viewer = pv_create();
    if (!viewer) {
        std::fprintf(stderr, "pv_create failed\n");
        return 2;
    }

    int sceneIdx = 0;
    if (sceneArg) {
        int idx = sceneIndexFromArg(sceneArg);
        if (idx < 0) {
            std::fprintf(stderr, "Unknown scene '%s'\n", sceneArg);
            pv_destroy(viewer);
            return 1;
        }
        sceneIdx = idx;
    }

    const char *sceneName = SceneInfos()[sceneIdx].name;
    if (!pv_load_scene(viewer, sceneName)) {
        std::fprintf(stderr, "loadScene failed: %s\n", pv_last_error(viewer));
        pv_destroy(viewer);
        return 1;
    }

    if (!pv_init_graphics(viewer, headless ? 1 : 0, width, height)) {
        std::fprintf(stderr, "initGraphics failed: %s\n", pv_last_error(viewer));
        pv_destroy(viewer);
        return 2;
    }

    if (headless) {
        // --load-state (docs/headless_cli.md section 1.5): the scene selected
        // above provides the body configuration; restore runtime state from
        // the JVSR file before any stepping. Failure exits 4 (section 2).
        if (loadStatePath) {
            if (!pv_state_load(viewer, loadStatePath)) {
                std::fprintf(stderr, "state load failed: %s\n", pv_last_error(viewer));
                pv_shutdown_graphics(viewer);
                pv_destroy(viewer);
                return 4;
            }
        }
        // Deterministic headless stepping: exactly `steps` fixed-dt physics
        // steps per rendered frame (total = frames * steps). No time_scale or
        // wall-clock dt is applied here.
        const float fixedDt = 1.0f / 60.0f;
        std::uint64_t totalSteps = 0;
        // --benchmark (docs/headless_cli.md section 1.4): sample buffers are
        // pre-sized here, before any timing begins, so the timed loop below
        // performs no heap allocation. The chrono calls only observe pv_step
        // / pv_render_frame; they never perturb the physics call sequence.
        std::vector<double> stepSamples;
        std::vector<double> frameSamples;
        std::size_t stepSampleCount = 0;
        std::size_t frameSampleCount = 0;
        if (benchmark) {
            // Warm-up accounting (section 1.4: "fixed warm-up of 10 steps
            // (discarded)", and BENCH steps=<n> is the number of *measured*
            // steps with "warm-up excluded"): the 10 warm-up pv_step calls
            // are not timed and are not counted in the BENCH steps= field or
            // in any sample, but they unavoidably advance the physics, so
            // they ARE counted in totalSteps. Consequently the logical step
            // count used by --hash-state/--save-state includes the warm-up:
            // e.g. --benchmark --frames F --steps S hashes the same final
            // state (and steps= value) as a non-benchmark run of
            // F*S + 10 steps. The measured run itself is driven by the
            // existing --frames/--steps arguments (section 1 defaults:
            // frames=1, steps=1 per frame), exactly as without --benchmark.
            constexpr int kBenchmarkWarmupSteps = 10;
            const std::uint64_t measuredSteps = static_cast<std::uint64_t>(frames) *
                                                static_cast<std::uint64_t>(steps);
            if (measuredSteps >
                static_cast<std::uint64_t>(std::numeric_limits<std::size_t>::max())) {
                std::fprintf(stderr, "hash/benchmark internal failure\n");
                pv_shutdown_graphics(viewer);
                pv_destroy(viewer);
                return 5;
            }
            try {
                stepSamples.resize(static_cast<std::size_t>(measuredSteps));
                frameSamples.resize(static_cast<std::size_t>(frames));
            } catch (...) {
                std::fprintf(stderr, "hash/benchmark internal failure\n");
                pv_shutdown_graphics(viewer);
                pv_destroy(viewer);
                return 5;
            }
            for (int w = 0; w < kBenchmarkWarmupSteps; ++w) {
                pv_step(viewer, fixedDt);
                ++totalSteps;
            }
        }
        for (int f = 0; f < frames; ++f) {
            for (int s = 0; s < steps; ++s) {
                if (benchmark) {
                    const auto stepStart = std::chrono::steady_clock::now();
                    pv_step(viewer, fixedDt);
                    const auto stepEnd = std::chrono::steady_clock::now();
                    stepSamples[stepSampleCount++] =
                        std::chrono::duration<double, std::milli>(stepEnd - stepStart).count();
                } else {
                    pv_step(viewer, fixedDt);
                }
                ++totalSteps;
            }
            int renderResult = 0;
            if (benchmark) {
                const auto frameStart = std::chrono::steady_clock::now();
                renderResult = pv_render_frame(viewer);
                const auto frameEnd = std::chrono::steady_clock::now();
                frameSamples[frameSampleCount++] =
                    std::chrono::duration<double, std::milli>(frameEnd - frameStart).count();
            } else {
                renderResult = pv_render_frame(viewer);
            }
            if (!renderResult) {
                std::fprintf(stderr, "renderFrame failed: %s\n", pv_last_error(viewer));
                pv_shutdown_graphics(viewer);
                pv_destroy(viewer);
                return 3;
            }
        }
        // --save-state (section 1.5): save right after the stepping loop,
        // before the PNG dump. Failure exits 4 (section 2).
        if (saveStatePath) {
            if (!pv_state_save(viewer, saveStatePath)) {
                std::fprintf(stderr, "state save failed: %s\n", pv_last_error(viewer));
                pv_shutdown_graphics(viewer);
                pv_destroy(viewer);
                return 4;
            }
        }
        // --benchmark (section 1.4): exactly one BENCH line, printed before
        // STATE_HASH when both are given (sections 1.4 and 1.8 rule 10).
        // Sorting for median/p95 happens only now, after timing has stopped.
        // Empty/incomplete samples are an internal failure, exit 5 (section
        // 2). steps= is the number of measured steps (warm-up excluded, see
        // the warm-up accounting comment above); bodies= is pv_get_body_count
        // after the run.
        if (benchmark) {
            double stepMsMedian = 0.0;
            double stepMsMean = 0.0;
            double stepMsP95 = 0.0;
            double frameMsMedian = 0.0;
            const bool samplesComplete =
                stepSampleCount == stepSamples.size() && !stepSamples.empty() &&
                frameSampleCount == frameSamples.size() && !frameSamples.empty();
            bool statsOk = false;
            if (samplesComplete) {
                std::sort(stepSamples.begin(), stepSamples.end());
                std::sort(frameSamples.begin(), frameSamples.end());
                statsOk = benchmarkMedian(stepSamples, &stepMsMedian) &&
                          benchmarkMean(stepSamples, &stepMsMean) &&
                          benchmarkP95(stepSamples, &stepMsP95) &&
                          benchmarkMedian(frameSamples, &frameMsMedian);
            }
            if (!statsOk) {
                std::fprintf(stderr, "hash/benchmark internal failure\n");
                pv_shutdown_graphics(viewer);
                pv_destroy(viewer);
                return 5;
            }
            const std::uint32_t bodies = pv_get_body_count(viewer);
            std::printf(
                "BENCH steps=%llu step_ms_median=%.3f step_ms_mean=%.3f step_ms_p95=%.3f "
                "frame_ms_median=%.3f bodies=%u\n",
                static_cast<unsigned long long>(
                    static_cast<std::uint64_t>(stepSampleCount)),
                stepMsMedian, stepMsMean, stepMsP95, frameMsMedian,
                static_cast<unsigned int>(bodies));
        }
        // --hash-state (section 1.3): computed after the loop and after any
        // save, so the hash always reflects the final state. Failure to
        // compute it exits 5 (section 2).
        if (hashState) {
            char hashHex[65] = {};
            // logicalSteps = step offset + steps executed this process
            // (docs/headless_cli.md section 1.3: the hashed step_count field and
            // the printed steps= value both use logicalSteps).
            const std::uint64_t logicalSteps = stepOffset + totalSteps;
            if (!computeStateHash(viewer, logicalSteps, sceneName, hashHex)) {
                std::fprintf(stderr, "hash/benchmark internal failure\n");
                pv_shutdown_graphics(viewer);
                pv_destroy(viewer);
                return 5;
            }
            std::printf("STATE_HASH=%s steps=%llu scene=%s\n", hashHex,
                        static_cast<unsigned long long>(logicalSteps), sceneName);
        }
        if (dumpPath) {
            if (!pv_dump_png(viewer, dumpPath)) {
                std::fprintf(stderr, "dumpPng failed: %s\n", pv_last_error(viewer));
            }
        }
        PVStats st{};
        pv_get_stats(viewer, &st);
        std::printf("jolt_viewer: rendered %d frames, scene %s, %dx%d\n",
                    frames, sceneName, width, height);
        pv_shutdown_graphics(viewer);
        pv_destroy(viewer);
        return 0;
    }

    // windowed
    for (int i = 0; i < frames || frames == 0; ++i) {
        pv_window_poll_events(viewer);
        if (pv_window_should_close(viewer)) break;
        pv_step(viewer, 1.0f / 60.0f);
        if (!pv_render_frame(viewer)) {
            std::fprintf(stderr, "renderFrame failed: %s\n", pv_last_error(viewer));
            pv_shutdown_graphics(viewer);
            pv_destroy(viewer);
            return 3;
        }
        if (frames > 0 && i + 1 >= frames) break;
    }
    while (!pv_window_should_close(viewer)) {
        pv_window_poll_events(viewer);
        pv_step(viewer, 1.0f / 60.0f);
        if (!pv_render_frame(viewer)) break;
    }
    if (dumpPath) pv_dump_png(viewer, dumpPath);
    pv_shutdown_graphics(viewer);
    pv_destroy(viewer);
    return 0;
}