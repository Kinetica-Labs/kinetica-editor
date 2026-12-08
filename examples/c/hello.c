/* The first rung in plain C (kinetica.h): a box falls on the floor and the answer of the step is printed - the same
   operations as over the wire and from C++, called through the shared library kinetica_c. Any language with a C FFI
   does the same four calls. Run it from the repository's root (it reads the sensor tables from ./data). */
#include "kinetica.h"

#include <stdio.h>
#include <string.h>

int main(void) {
    ke_scene* scene = ke_open("data");
    if (!scene) return fprintf(stderr, "%s\n", ke_error(NULL)), 1;
    char* added = ke_call(scene, "scene_add", "{\"shape\":\"box\",\"role\":\"rigid\",\"position\":[0,1,0]}");
    const char* at = strstr(added, "\"id\":");
    int box = 0;
    if (at) sscanf(at + 5, "%d", &box);
    ke_free(added);
    ke_free(ke_call(scene, "sim_step", "{\"frames\":60,\"state\":false}"));
    char args[64], *height;
    snprintf(args, sizeof args, "{\"objects\":[%d]}", box);
    height = ke_call(scene, "sim_measure", args); /* channels with units: "<id>/centre y" among them */
    printf("%s\n", height);
    const int ok = box > 0 && strstr(height, "\"ok\":true") != NULL;
    ke_free(height);
    ke_close(scene);
    return ok ? 0 : 1;
}
