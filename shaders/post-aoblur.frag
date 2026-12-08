// The occlusion's noise taken out: a 4 x 4 box blur that keeps its edges - a tap counts by how near its depth is to the pixel's.
in vec2 vUV;
out vec4 o;
uniform sampler2D uAo, uDepth;
uniform vec2 uTexel;
void main() {
    float d0 = texture(uDepth, vUV).r, sum = 0.0, weight = 0.0;
    for (int j = -2; j < 2; ++j)
        for (int i = -2; i < 2; ++i) {
            vec2 uv = vUV + (vec2(float(i), float(j)) + 0.5) * uTexel;
            float w = 1.0 / (1.0 + 4000.0 * abs(texture(uDepth, uv).r - d0)); // depth is non-linear: near things differ most
            sum += texture(uAo, uv).r * w, weight += w;
        }
    o = vec4(vec3(sum / max(weight, 1e-4)), 1.0);
}
