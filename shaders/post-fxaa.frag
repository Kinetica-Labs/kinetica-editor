// Edge smoothing by the picture alone (FXAA, after Timothy Lottes): where the luma jumps, the pixel is blended along the edge; elsewhere it is left as it is.
in vec2 vUV;
out vec4 o;
uniform sampler2D uTex;
uniform vec2 uTexel;
float luma(vec3 c) { return dot(c, vec3(0.299, 0.587, 0.114)); }
void main() {
    vec3 rgbM = texture(uTex, vUV).rgb;
    vec3 rgbNW = texture(uTex, vUV + vec2(-1.0, -1.0) * uTexel).rgb, rgbNE = texture(uTex, vUV + vec2(1.0, -1.0) * uTexel).rgb;
    vec3 rgbSW = texture(uTex, vUV + vec2(-1.0, 1.0) * uTexel).rgb, rgbSE = texture(uTex, vUV + vec2(1.0, 1.0) * uTexel).rgb;
    float lM = luma(rgbM), lNW = luma(rgbNW), lNE = luma(rgbNE), lSW = luma(rgbSW), lSE = luma(rgbSE);
    float lMin = min(lM, min(min(lNW, lNE), min(lSW, lSE))), lMax = max(lM, max(max(lNW, lNE), max(lSW, lSE)));
    if (lMax - lMin < max(0.0312, lMax * 0.125)) { o = vec4(rgbM, 1.0); return; } // no edge here
    vec2 dir = vec2(-((lNW + lNE) - (lSW + lSE)), (lNW + lSW) - (lNE + lSE));
    float reduce = max((lNW + lNE + lSW + lSE) * 0.25 * 0.125, 1.0 / 128.0);
    float rcp = 1.0 / (min(abs(dir.x), abs(dir.y)) + reduce);
    dir = clamp(dir * rcp, vec2(-8.0), vec2(8.0)) * uTexel;
    vec3 a = 0.5 * (texture(uTex, vUV + dir * (1.0 / 3.0 - 0.5)).rgb + texture(uTex, vUV + dir * (2.0 / 3.0 - 0.5)).rgb);
    vec3 b = a * 0.5 + 0.25 * (texture(uTex, vUV + dir * -0.5).rgb + texture(uTex, vUV + dir * 0.5).rgb);
    float lB = luma(b);
    o = vec4((lB < lMin || lB > lMax) ? a : b, 1.0);
}
