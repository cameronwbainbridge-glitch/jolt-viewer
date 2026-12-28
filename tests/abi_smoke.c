#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "PhysicsViewer/PhysicsViewer.h"

static int failures = 0;

#define CHECK(cond, name, detail) do { \
    if (cond) { printf("PASS %s\n", (name)); } \
    else { printf("FAIL %s: %s\n", (name), (detail)); failures++; } \
} while (0)

int main(void) {
    PVViewer *v = pv_create();
    CHECK(v != NULL, "pv_create", "returned NULL");

    if (!v) return 1;

    uint32_t n = pv_scene_count();
    printf("INFO scene_count=%u\n", n);
    CHECK(n == 6, "pv_scene_count", "expected 6 scenes");

    for (uint32_t i = 0; i < n; i++) {
        const char *name = pv_scene_name(i);
        char buf[256];
        snprintf(buf, sizeof(buf), "scene %u name non-null", i);
        CHECK(name != NULL && name[0] != '\0', buf, "null/empty name");

        int loaded = pv_load_scene(v, name);
        snprintf(buf, sizeof(buf), "load scene %u (%s)", i, name ? name : "?");
        CHECK(loaded != 0, buf, "pv_load_scene returned 0");

        /* step 10 frames */
        for (int f = 0; f < 10; f++) {
            pv_step(v, 1.0f / 60.0f);
        }
        snprintf(buf, sizeof(buf), "step 10 frames scene %u", i);
        CHECK(1, buf, ""); /* reached here => no crash */

        PVStats st;
        memset(&st, 0, sizeof(st));
        pv_get_stats(v, &st);
        snprintf(buf, sizeof(buf), "stats active_bodies scene %u", i);
        /* ABI stub currently reports 0; record but don't crash. */
        if (st.active_bodies == 0) {
            printf("FAIL %s: active_bodies=0\n", buf);
            failures++;
        } else {
            printf("PASS %s\n", buf);
        }
    }

    /* body count sanity */
    uint32_t bc = pv_get_body_count(v);
    if (bc == 0) {
        printf("FAIL body_count_sanity: got 0\n");
        failures++;
    } else {
        printf("PASS body_count_sanity\n");
    }

    /* dump PNG not in ABI (gap) */
    printf("SKIP pv_dump_png: not declared in header (impl_plan gap)\n");

    pv_destroy(v);
    printf("PASS pv_destroy\n");

    if (failures) {
        printf("RESULT: %d FAILURES\n", failures);
        return 1;
    }
    printf("RESULT: ALL PASS\n");
    return 0;
}
