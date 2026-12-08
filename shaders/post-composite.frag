// The picture, shaded by the occlusion (darker in creases and under things) and lit by the glow round what is bright, with a faint vignette.
in vec2 vUV;
out vec4 o;
uniform sampler2D uScene, uAo, uGlow, uDepth;
uniform float uAoStrength, uGlowStrength;
uniform vec2 uAoTexel; // of the occlusion (half size), in uv
// The occlusion is made at half size; laid over the picture by bilinear blending its edge went in steps of two pixels along the lower edge of a thing
// standing on a plate. Here each of the four texels round the pixel counts by how near its depth is to the pixel's own, so the edge follows the full-size contour.
float occlusionHere() {
    vec2 f = vUV / uAoTexel - 0.5;
    vec2 base = floor(f), frac = f - base;
    float d0 = texture(uDepth, vUV).r, sum = 0.0, weight = 0.0;
    for (int j = 0; j < 2; ++j)
        for (int i = 0; i < 2; ++i) {
            vec2 uv = (base + vec2(float(i), float(j)) + 0.5) * uAoTexel;
            float bilinear = (i == 0 ? 1.0 - frac.x : frac.x) * (j == 0 ? 1.0 - frac.y : frac.y);
            float w = bilinear / (0.001 + 3000.0 * abs(texture(uDepth, uv).r - d0));
            sum += texture(uAo, uv).r * w, weight += w;
        }
    return sum / max(weight, 1e-6);
}
void main() {
    vec3 c = texture(uScene, vUV).rgb;
    float ao = occlusionHere();
    c *= mix(1.0, ao, uAoStrength);
    c += texture(uGlow, vUV).rgb * uGlowStrength;
    vec2 q = vUV - 0.5;
    c *= 1.0 - 0.28 * dot(q, q);
    o = vec4(c, 1.0);
}
