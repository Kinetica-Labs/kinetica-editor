// Wireframe boxes, instanced: one draw call for every body (Viewport::drawBodiesWire). A body is the 12 edges of its mesh's
// bounding box, put at its pose by the per-instance matrix (the pose times the box's centre and size) in the per-instance colour.
// The host prepends #version 130 or #version 330 core.
in vec3 aPos;                 // a corner of the unit box, -0.5 .. 0.5
in vec4 aM0, aM1, aM2, aM3;   // the instance's matrix, by columns
in vec4 aCol;
uniform mat4 uVP;
out vec4 vCol;
void main() {
    vCol = aCol;
    gl_Position = uVP * (mat4(aM0, aM1, aM2, aM3) * vec4(aPos, 1.0));
}
