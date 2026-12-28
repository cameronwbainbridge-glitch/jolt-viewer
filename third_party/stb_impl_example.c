/* Example translation unit showing intended stb_image_write usage. */
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"

#include <stdio.h>
#include <stdlib.h>

int main(void) {
    const int w = 4, h = 4;
    unsigned char *img = (unsigned char *)malloc(w * h * 4);
    if (!img) return 1;
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) {
            int i = (y * w + x) * 4;
            img[i + 0] = (unsigned char)(x * 64);
            img[i + 1] = (unsigned char)(y * 64);
            img[i + 2] = 128;
            img[i + 3] = 255;
        }
    int ok = stbi_write_png("/tmp/opencode/pngwork/example.png", w, h, 4, img, w * 4);
    free(img);
    printf("wrote example.png: %d\n", ok);
    return ok ? 0 : 1;
}
