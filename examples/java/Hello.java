// The first rung from Java, the same as examples/c/hello.c: a box falls on the floor and the answer of the measure is
// printed. From the repository root: java -Djava.library.path=build -cp build/java examples/java/Hello.java
import kinetica.Scene;

public class Hello {
    public static void main(String[] args) {
        try (Scene scene = new Scene("data")) {
            String added = scene.call("scene_add", "{\"shape\":\"box\",\"role\":\"rigid\",\"position\":[0,1,0]}");
            int box = Integer.parseInt(added.replaceAll(".*\"id\":(\\d+).*", "$1"));
            scene.call("sim_step", "{\"frames\":60,\"state\":false}");
            String height = scene.call("sim_measure", "{\"objects\":[" + box + "]}");
            System.out.println(height);
            System.exit(box > 0 && height.contains("\"ok\":true") ? 0 : 1);
        }
    }
}
