// The picture, shaded by the occlusion (darker in creases and under things) and lit by the glow round what is bright, with a faint vignette.
in vec2 vUV;
out vec4 o;
uniform sampler2D uScene, uAo, uGlow;
uniform float uAoStrength, uGlowStrength;
void main() {
    vec3 c = texture(uScene, vUV).rgb;
    float ao = texture(uAo, vUV).r;
    c *= mix(1.0, ao, uAoStrength);
    c += texture(uGlow, vUV).rgb * uGlowStrength;
    vec2 q = vUV - 0.5;
    c *= 1.0 - 0.28 * dot(q, q);
    o = vec4(c, 1.0);
}
