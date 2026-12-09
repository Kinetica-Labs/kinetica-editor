// The first rung from Java, the same as examples/c/hello.c: a box falls on the floor and the answer of the measure is
// printed - by the operations' own classes (level 2, Ops.java). From the repository root:
// java -Djava.library.path=build -cp build/java examples/java/Hello.java
import kinetica.Ops;
import kinetica.Scene;

public class Hello {
    public static void main(String[] args) {
        try (Scene scene = new Scene("data")) {
            String added = scene.run(new Ops.SceneAdd("box").role("rigid").position(0, 1, 0));
            long box = Long.parseLong(added.replaceAll(".*\"id\":(\\d+).*", "$1"));
            scene.run(new Ops.SimStep().frames(60).state(false));
            String height = scene.run(new Ops.SimMeasure().objects(box));
            System.out.println(height);
            System.exit(box > 0 && height.contains("\"ok\":true") ? 0 : 1);
        }
    }
}
