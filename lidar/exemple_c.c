#include "lidar_lab.h"
#include <stdio.h>

int main(void) {
    LvScene* scene = lv_create();
    if (!scene) return 1;

    const LvVec3 vertices[] = {{-1, 5, -1}, {1, 5, -1}, {1, 5, 1}, {-1, 5, 1}};
    const LvTriangle triangles[] = {{0, 1, 2, 101, 0.5f, 0.0f}, {0, 2, 3, 101, 0.5f, 0.0f}};
    const LvPose identity = {{0, 0, 0}, {0, 0, 0, 1}};
    uint32_t mesh;
    if (lv_add_mesh(scene, vertices, 4, triangles, 2, &mesh) != LV_OK) {
        lv_destroy(scene);
        return 1;
    }

    const LvInstance world = {7, mesh, identity, identity};
    const LvOptics optics = {0.4, 100.0, 0.0};
    const LvRay ray = {50000000, {0, 0, 0}, {0, 1, 0}};
    LvResult result;
    int ok = lv_set_snapshot(scene, 0, 100000000, &world, 1) == LV_OK &&
             lv_trace(scene, &ray, 1, &optics, &result) == LV_OK &&
             result.flags == 0 && result.echo_count == 1 && result.echoes[0].distance_m == 5.0 &&
             result.echoes[0].instance_id == 7 && result.echoes[0].surface_id == 101;
    if (ok) printf("C ABI: 1 echo, %.3f m, signal %.6f\n", result.echoes[0].distance_m, result.echoes[0].signal);
    lv_destroy(scene);
    return ok ? 0 : 1;
}
