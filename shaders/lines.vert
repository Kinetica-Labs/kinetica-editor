// World-space position and optional opacity (defaults to 1 for ordinary glyphs).
// The host prepends #version 130 or #version 330 core.
in vec4 aPos;
out float opacity;
uniform mat4 uVP;
void main() {
    gl_Position = uVP * vec4(aPos.xyz, 1.0);
    opacity = aPos.w;
}
