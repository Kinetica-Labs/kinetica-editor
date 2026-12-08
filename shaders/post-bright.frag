// What glows: the bright part of the picture (a highlight, a lamp, a metal edge in the light), at half size.
in vec2 vUV;
out vec4 o;
uniform sampler2D uScene;
void main() {
    vec3 c = texture(uScene, vUV).rgb;
    float l = dot(c, vec3(0.299, 0.587, 0.114));
    o = vec4(c * smoothstep(0.62, 0.98, l), 1.0);
}
