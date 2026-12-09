// Kinetica's core from Java: a Scene and call - an operation of ops_list by name, its arguments and its answer as JSON
// text, as the wire and kinetica.h carry them. The bridge is kinetica_jni (clients/java/kinetica_jni.c, built by CMake
// beside kinetica_c when a JDK is found); text crosses it as UTF-8 bytes, not JNI's modified UTF-8.
package kinetica;

import java.nio.charset.StandardCharsets;

/** One scene of the core; one thread at a time, one per process is the supported use. */
public final class Scene implements AutoCloseable {
    static {
        System.loadLibrary("kinetica_jni");
    }

    private static native long open(byte[] dataDir);
    private static native byte[] call(long scene, byte[] op, byte[] argsJson);
    private static native byte[] error();
    private static native void close(long scene);

    private long raw;

    private static byte[] utf8(String s) {
        return s.getBytes(StandardCharsets.UTF_8);
    }

    /** A scene with the sensor tables of dataDir/sensors ("" - none); throws with the reason when it cannot open. */
    public Scene(String dataDir) {
        raw = open(utf8(dataDir));
        if (raw == 0) throw new IllegalStateException(new String(error(), StandardCharsets.UTF_8));
    }

    /** An operation with its arguments as a JSON object ("" - none): its answer, {"ok": true, ...} or
     *  {"ok": false, "error": ...} - a mistake never throws and leaves the scene as it was. */
    public String call(String op, String argsJson) {
        if (raw == 0) throw new IllegalStateException("the scene is closed");
        return new String(call(raw, utf8(op), utf8(argsJson)), StandardCharsets.UTF_8);
    }

    /** An operation of level 2 (Ops.java): scene.run(new Ops.SceneAdd("box").position(0, 1, 0)). */
    public String run(Ops.Operation op) {
        return call(op.opName(), op.argsJson());
    }

    @Override
    public void close() {
        if (raw != 0) close(raw);
        raw = 0;
    }
}
