/* The bridge of clients/java/kinetica/Scene.java to the C facade (kinetica.h): its four natives, text as UTF-8 bytes
   both ways (a NUL-terminated copy in, the answer's bytes out). */
#include "kinetica.h"

#include <jni.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static char* text(JNIEnv* env, jbyteArray bytes) {
    const jsize n = bytes ? (*env)->GetArrayLength(env, bytes) : 0;
    char* out = malloc((size_t)n + 1);
    if (!out) return NULL;
    if (n) (*env)->GetByteArrayRegion(env, bytes, 0, n, (jbyte*)out);
    out[n] = 0;
    return out;
}

static jbyteArray bytesOf(JNIEnv* env, const char* s) {
    const jsize n = (jsize)strlen(s);
    jbyteArray out = (*env)->NewByteArray(env, n);
    if (out) (*env)->SetByteArrayRegion(env, out, 0, n, (const jbyte*)s);
    return out;
}

JNIEXPORT jlong JNICALL Java_kinetica_Scene_open(JNIEnv* env, jclass cls, jbyteArray dir) {
    char* d = text(env, dir);
    ke_scene* s = d ? ke_open(d) : NULL;
    free(d);
    (void)cls;
    return (jlong)(intptr_t)s;
}

JNIEXPORT jbyteArray JNICALL Java_kinetica_Scene_call(JNIEnv* env, jclass cls, jlong scene, jbyteArray op, jbyteArray args) {
    char *o = text(env, op), *a = text(env, args);
    char* answer = ke_call((ke_scene*)(intptr_t)scene, o ? o : "", a ? a : "");
    jbyteArray out = bytesOf(env, answer);
    ke_free(answer), free(o), free(a);
    (void)cls;
    return out;
}

JNIEXPORT jbyteArray JNICALL Java_kinetica_Scene_error(JNIEnv* env, jclass cls) {
    (void)cls;
    return bytesOf(env, ke_error(NULL));
}

JNIEXPORT void JNICALL Java_kinetica_Scene_close(JNIEnv* env, jclass cls, jlong scene) {
    (void)env, (void)cls;
    ke_close((ke_scene*)(intptr_t)scene);
}
