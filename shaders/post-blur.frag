// A separable Gaussian of nine taps in five fetches (the linear-sampling trick), along uDir; the glow's two passes.
in vec2 vUV;
out vec4 o;
uniform sampler2D uTex;
uniform vec2 uDir; // one texel of the source along the axis
void main() {
    const float w0 = 0.2270270270, w1 = 0.3162162162, w2 = 0.0702702703;
    const float o1 = 1.3846153846, o2 = 3.2307692308;
    vec3 c = texture(uTex, vUV).rgb * w0;
    c += texture(uTex, vUV + uDir * o1).rgb * w1 + texture(uTex, vUV - uDir * o1).rgb * w1;
    c += texture(uTex, vUV + uDir * o2).rgb * w2 + texture(uTex, vUV - uDir * o2).rgb * w2;
    o = vec4(c, 1.0);
}
