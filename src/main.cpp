#include "PhysicsViewer/PhysicsViewer.h"
#include "PhysicsViewer/Scenes.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

static void printHelp(const char *prog) {
    std::printf("Usage: %s [options]\n", prog);
    std::printf("  --help            Show this help and exit\n");
    std::printf("  --list-scenes     List available scenes and exit\n");
    std::printf("  --headless        Run without a window (headless mode)\n");
    std::printf("  --frames N        Number of frames to run (default: 1)\n");
    std::printf("  --scene NAME      Scene to load (name or index)\n");
    std::printf("  --dump-png PATH   Dump a PNG frame to PATH\n");
    std::printf("  --width W         Render width (default 1280)\n");
    std::printf("  --height H        Render height (default 720)\n");
}

static int sceneIndexFromArg(const char *arg) {
    // try index
    char *end = nullptr;
    long v = std::strtol(arg, &end, 10);
    if (end && *end == '\0' && v >= 0 && v < (long)SceneInfoCount()) {
        return (int)v;
    }
    for (uint32_t i = 0; i < SceneInfoCount(); ++i) {
        const PVSceneInfo *infos = SceneInfos();
        if (infos[i].name && std::strcmp(infos[i].name, arg) == 0) return (int)i;
    }
    return -1;
}

int main(int argc, char **argv) {
    bool headless = false;
    int frames = 1;
    const char *sceneArg = nullptr;
    const char *dumpPng = nullptr;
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
        } else if (std::strcmp(argv[i], "--frames") == 0 && i + 1 < argc) {
            frames = std::atoi(argv[++i]);
            if (frames < 1) frames = 1;
        } else if (std::strcmp(argv[i], "--scene") == 0 && i + 1 < argc) {
            sceneArg = argv[++i];
        } else if (std::strcmp(argv[i], "--dump-png") == 0 && i + 1 < argc) {
            dumpPng = argv[++i];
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
        for (int i = 0; i < frames; ++i) {
            pv_step(viewer, 1.0f / 60.0f);
            if (!pv_render_frame(viewer)) {
                std::fprintf(stderr, "renderFrame failed: %s\n", pv_last_error(viewer));
                pv_shutdown_graphics(viewer);
                pv_destroy(viewer);
                return 3;
            }
        }
        if (dumpPng) {
            if (!pv_dump_png(viewer, dumpPng)) {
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
    if (dumpPng) pv_dump_png(viewer, dumpPng);
    pv_shutdown_graphics(viewer);
    pv_destroy(viewer);
    return 0;
}