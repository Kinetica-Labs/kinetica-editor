// Interpolate opacity along the trail, preserving the layer's depth-pass alpha.
// The host prepends #version 130 or #version 330 core.
uniform vec4 uColor;
in float opacity;
out vec4 o;
void main() {
    o = vec4(uColor.rgb, uColor.a * opacity);
}
