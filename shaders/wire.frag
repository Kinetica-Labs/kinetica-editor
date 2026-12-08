// wire.frag: the instance's colour (wire.vert).
// The host prepends #version 130 or #version 330 core.
in vec4 vCol;
out vec4 o;
void main() {
    o = vCol;
}
