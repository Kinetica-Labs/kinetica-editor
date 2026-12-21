// Lit surfaces (mesh.vert says how they are lit): a triplanar pattern or picture, a surface-gradient
// bump, a normal map, see-through glass and optional shadows.
// The host prepends #version 130 or #version 330 core.
in vec3 vN;
in vec3 vPosV;
in vec3 vColor;
in vec2 vUV;
in float vGloss;
uniform int uUvMap; // 1: a picture (uTextureKind 2) is laid by the mesh's own UV, not by the world
in vec3 vMaterialPos, vMaterialNormal;
uniform int uTextureKind;
uniform vec4 uEmission; // sRGB and relative intensity, independent of reflected light
uniform float uTextureRepeats;
uniform sampler2D uAlbedo, uHeightMap;
uniform int uHeightMapEnabled;
uniform float uBumpHeight;
uniform sampler2D uNormalMap;
uniform int uNormalMapEnabled;
uniform mat4 uModel, uView;
uniform mat3 uTextureFrame;
// Material: project along three axes and blend by the surface normal.
float checker(vec2 uv) {
    vec2 cell = floor(uv * 2.0);
    return mix(0.08, 0.95, mod(cell.x + cell.y, 2.0));
}
// A speckle: each cell the body's colour times a grey from a hash of its index, no period (ke::TextureKind::Speckle).
float speckle(vec2 uv) {
    vec2 cell = floor(uv * 2.0);
    uint h = uint(int(cell.x)) * 73856093u ^ uint(int(cell.y)) * 19349663u ^ 0x9e3779b9u;
    h ^= h >> 16u; h *= 0x7feb352du; h ^= h >> 15u; h *= 0x846ca68bu; h ^= h >> 16u;
    return 0.08 + 0.87 * float(h >> 8u) / 16777216.0;
}
// A cell's grey in [0, 1), and value noise over the cells.
float cellValue(ivec2 c) {
    uint h = uint(c.x) * 73856093u ^ uint(c.y) * 19349663u ^ 0x9e3779b9u;
    h ^= h >> 16u; h *= 0x7feb352du; h ^= h >> 15u; h *= 0x846ca68bu; h ^= h >> 16u;
    return float(h >> 8u) / 16777216.0;
}
float valueNoise(vec2 s) {
    vec2 i = floor(s), f = s - i, u = f * f * (3.0 - 2.0 * f);
    ivec2 c = ivec2(i);
    return mix(mix(cellValue(c), cellValue(c + ivec2(1, 0)), u.x), mix(cellValue(c + ivec2(0, 1)), cellValue(c + ivec2(1, 1)), u.x), u.y);
}
// A granite: four octaves of value noise and round grains dark and light (ke::TextureKind::Stone); uv in repeats, two cells each.
float stone(vec2 uv) {
    vec2 s = uv * 2.0;
    float n = 0.5 * valueNoise(s) + 0.25 * valueNoise(2.0 * s + vec2(17.3, 5.1)) + 0.125 * valueNoise(4.0 * s + vec2(3.7, 29.9)) +
              0.0625 * valueNoise(8.0 * s + vec2(41.2, 13.4));
    vec2 f8 = 8.0 * s, i8 = floor(f8);
    ivec2 c8 = ivec2(i8);
    float g = cellValue(c8 + ivec2(1013, 7919));
    float fleck = 0.0;
    if (g > 0.70) { // a round grain, its centre a hash within the cell, its edge soft
        vec2 d = f8 - i8 - vec2(0.3 + 0.4 * cellValue(c8 + ivec2(2027, 113)), 0.3 + 0.4 * cellValue(c8 + ivec2(331, 4093)));
        fleck = clamp((0.09 - dot(d, d)) / 0.03, 0.0, 1.0) * (g > 0.85 ? -0.30 : 0.18);
    }
    return clamp(0.66 + 0.9 * (n - 0.47) + fleck, 0.05, 1.0);
}
// The material's pattern at this point, once a pixel: a picture's colour (2), a checker's grey (1), or a grey the
// colour is multiplied by (3 speckle, 4 stone), projected along the three axes and blended by the surface normal
// (triplanar). A procedural projection whose weight is under 0.4 % is left out: a floor is one projection, not three -
// the granite is twenty hashes a projection, and a GPU's whole frame went to it. A picture keeps its three reads: a
// read inside a branch has no derivatives for its mip level.
vec3 surfacePattern() {
    vec3 n = pow(abs(vMaterialNormal), vec3(8.0));
    n /= max(n.x + n.y + n.z, 1e-8);
    vec3 p = vMaterialPos * uTextureRepeats;
    if (uTextureKind == 2 && uUvMap == 1) return texture(uAlbedo, vUV).rgb;
    if (uTextureKind == 2)
        return n.x * texture(uAlbedo, p.zy + vec2(0.5)).rgb + n.y * texture(uAlbedo, p.xz + vec2(0.5)).rgb + n.z * texture(uAlbedo, p.xy + vec2(0.5)).rgb;
    float g = 0.0;
    if (n.x > 0.004) g += n.x * (uTextureKind == 4 ? stone(p.zy) : uTextureKind == 3 ? speckle(p.zy) : checker(p.zy));
    if (n.y > 0.004) g += n.y * (uTextureKind == 4 ? stone(p.xz) : uTextureKind == 3 ? speckle(p.xz) : checker(p.xz));
    if (n.z > 0.004) g += n.z * (uTextureKind == 4 ? stone(p.xy) : uTextureKind == 3 ? speckle(p.xy) : checker(p.xy));
    return vec3(g);
}
vec3 surfaceAlbedo(vec3 color, vec3 pattern) {
    return uTextureKind == 0 ? color : uTextureKind == 1 || uTextureKind == 2 ? pattern : color * pattern;
}
// Surface gradient: solve grad(h).dPdx = dhdx and grad(h).dPdy = dhdy.
float materialHeight(vec3 pattern) {
    if (uHeightMapEnabled != 0) {
        vec3 n = pow(abs(vMaterialNormal), vec3(8.0));
        n /= max(n.x + n.y + n.z, 1e-8);
        vec3 p = vMaterialPos * uTextureRepeats;
        vec3 h = n.x * texture(uHeightMap, p.zy + vec2(0.5)).rgb +
                 n.y * texture(uHeightMap, p.xz + vec2(0.5)).rgb +
                 n.z * texture(uHeightMap, p.xy + vec2(0.5)).rgb;
        return dot(h, vec3(0.2126, 0.7152, 0.0722));
    }
    return dot(surfaceAlbedo(vec3(0.5), pattern), vec3(0.2126, 0.7152, 0.0722)); // the pattern itself, its grey
}
vec3 bumpedNormal(vec3 normal, vec3 pattern) {
    if (uBumpHeight <= 0.0) return normal;
    float height = materialHeight(pattern);
    vec3 dx = dFdx(vPosV), dy = dFdy(vPosV);
    vec3 r1 = cross(dy, normal), r2 = cross(normal, dx);
    float det = dot(dx, r1);
    if (abs(det) < 1e-20) return normal;
    vec3 gradient = dFdx(height) * r1 + dFdy(height) * r2;
    return normalize(abs(det) * normal - sign(det) * uBumpHeight * gradient);
}
// A normal map (green up), read as the picture is - along the three axes of the material's frame. Each reading is
// turned from its own plane into the frame, leaning on the surface's own normal there, and the three are blended by
// the same weights as the picture; then out of the frame into the view, where the lights are.
vec3 mappedNormal(vec3 normal) {
    if (uNormalMapEnabled == 0) return normal;
    vec3 m = normalize(vMaterialNormal);
    vec3 w = pow(abs(m), vec3(8.0));
    w /= max(w.x + w.y + w.z, 1e-8);
    vec3 p = vMaterialPos * uTextureRepeats;
    vec3 tx = texture(uNormalMap, p.zy + vec2(0.5)).xyz * 2.0 - 1.0;
    vec3 ty = texture(uNormalMap, p.xz + vec2(0.5)).xyz * 2.0 - 1.0;
    vec3 tz = texture(uNormalMap, p.xy + vec2(0.5)).xyz * 2.0 - 1.0;
    tx = vec3(tx.xy + m.zy, abs(tx.z) * m.x);
    ty = vec3(ty.xy + m.xz, abs(ty.z) * m.y);
    tz = vec3(tz.xy + m.xy, abs(tz.z) * m.z);
    vec3 inFrame = normalize(tx.zyx * w.x + ty.xzy * w.y + tz.xyz * w.z);
    vec3 seen = normalize(mat3(uView) * mat3(uModel) * (transpose(uTextureFrame) * inFrame));
    return dot(normalize(vN), normal) < 0.0 ? -seen : seen; // a face seen from behind: turned as its own normal was
}
uniform vec3 uColor;
uniform int uVertexColor; // 1: the mesh's own colours (a model's materials) instead of uColor
uniform float uAlpha; // < 1: glass (drawn blended, after everything opaque); 1 from the build on (OpenGL ES takes no initializer)
uniform int uLightCount;     // the scene's lights, up to 8: suns, lamps and spotlights
uniform vec3 uLightPos[8], uLightDir[8], uLightColor[8]; // uLightDir: where it shines; colour * intensity
uniform float uLightRange[8], uLightCosOuter[8], uLightCosInner[8]; // a lamp: cosines -2 and -1 (no cone)
uniform int uLightSun[8];    // 1: a sun - parallel light along uLightDir, no fading, no cone
uniform int uLightShadow[8]; // the shadow map it casts with (0 .. 3), -1: no shadow
uniform int uDots;           // 1: a stereo camera's projector lights what its eye films (Viewport::paintEye)
uniform vec3 uDotsOrigin;    // the projector, in the eye's frame
uniform mat3 uDotsFrame;     // its axes in the eye's frame: x ahead, y left, z up
uniform float uDotsTan;      // the tangent of half its field
out vec4 o;
#ifdef KE_SHADOWS
// The four shadow maps. GLSL 1.30 cannot pick a sampler by a variable index, so each one has its own
// name: a depth map for a sun or a spotlight, a cube of distances for a lamp.
uniform sampler2D uShadowMap0, uShadowMap1, uShadowMap2, uShadowMap3;
uniform samplerCube uShadowCube0, uShadowCube1, uShadowCube2, uShadowCube3;
uniform mat4 uShadowFromView[4]; // view space -> the depth map's [0, 1] cube (sun, spotlight)
uniform vec2 uShadowLens[4];     // a spotlight's near and far plane (to make its depth linear); 0 0: a sun
uniform float uShadowTexel[4];   // one texel of the depth map, in [0, 1] units
uniform float uShadowWorld[4];   // one texel in metres: a sun's map as it is, a spotlight's at one metre from the light (times the distance)
uniform vec3 uShadowLamp[4];     // a lamp's position in the world
uniform float uShadowFar[4];     // a lamp's cube holds distance / uShadowFar
uniform mat4 uViewToWorld;       // the lamps' cubes live in world space

// A depth read from a spotlight's map (0 .. 1, crowded near the far plane) back as a distance along
// its axis: the inverse of the perspective depth, z = 2 n f / (f + n - (2 d - 1)(f - n)).
float linearDepth(float d, vec2 lens) {
    return 2.0 * lens.x * lens.y / (lens.y + lens.x - (2.0 * d - 1.0) * (lens.y - lens.x));
}

// The thirty-two taps of the shadow filter: a disc of 3 texels, laid out by the golden angle.
const vec2 kPcf[32] = vec2[32](
    vec2(0.3750, 0.0000), vec2(-0.4789, 0.4387), vec2(0.0733, -0.8353), vec2(0.6037, 0.7874),
    vec2(-1.1078, -0.1960), vec2(1.0494, -0.6675), vec2(-0.3510, 1.3057), vec2(-0.6694, -1.2889),
    vec2(1.4523, 0.5304), vec2(-1.5109, 0.6237), vec2(0.7284, -1.5565), vec2(0.5382, 1.7160),
    vec2(-1.6223, -0.9401), vec2(1.9031, -0.4184), vec2(-1.1614, 1.6520), vec2(-0.2683, -2.0706),
    vec2(1.6472, 1.3883), vec2(-2.2166, 0.0917), vec2(1.6169, -1.6090), vec2(-0.1082, 2.3394),
    vec2(-1.5385, -1.8436), vec2(2.4371, 0.3279), vec2(-2.0649, 1.4367), vec2(0.5643, -2.5082),
    vec2(1.3051, 2.2776), vec2(-2.5513, -0.8139), vec2(2.4783, -1.1450), vec2(-1.0737, 2.5655),
    vec2(-0.9582, -2.6641), vec2(2.5497, 1.3401), vec2(-2.8321, 0.7465), vec2(1.6098, -2.5036));

// How much of a sun or a spotlight reaches this point: its depth map holds, in every direction from
// the light, the depth of the nearest surface; the point is lit where it is not deeper. The fraction of thirty-two texels around it
// that it is in front of softens the edge (percentage-closer filtering); the disc of taps is turned a different way at each pixel (interleaved
// gradient noise), so that the edge is soft and fine-grained, not stepped as a square of nine taps made it. A lit face must not shadow itself:
// the point is looked up a little off its surface, along the normal, by as much as a texel and more where the light is low (normal offset: it
// follows the slope of the face, which a bias of depth alone cannot - on a plate lit from the side that bias made a row of teeth in the
// shadow of a thing standing on it), and a small bias of depth is left for what the offset does not catch.
float litByMap(sampler2D map, int s, vec3 n, vec3 l) {
    bool spot = uShadowLens[s].y > 0.0;
    vec4 h0 = uShadowFromView[s] * vec4(vPosV, 1.0);
    if (h0.w <= 0.0) return 1.0;
    float texel = uShadowWorld[s] * (spot ? linearDepth(clamp(h0.z / h0.w, 0.0, 1.0), uShadowLens[s]) : 1.0);
    float cosL = clamp(dot(n, l), 0.0, 1.0);
    vec4 h = uShadowFromView[s] * vec4(vPosV + n * texel * (0.6 + 2.2 * sqrt(1.0 - cosL * cosL)), 1.0);
    vec3 p = h.xyz / h.w;
    if (h.w <= 0.0 || p.x < 0.0 || p.x > 1.0 || p.y < 0.0 || p.y > 1.0 || p.z > 1.0) return 1.0;
    float here = spot ? linearDepth(p.z, uShadowLens[s]) : p.z;
    float bias = spot ? 0.0008 + 0.0012 * here : 0.001;
    float turn = 6.2831853 * fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715))));
    mat2 rot = mat2(cos(turn), sin(turn), -sin(turn), cos(turn));
    float lit = 0.0;
    for (int i = 0; i < 32; ++i) {
        float stored = texture(map, p.xy + rot * kPcf[i] * uShadowTexel[s]).r;
        if (spot) stored = linearDepth(stored, uShadowLens[s]);
        lit += here - bias <= stored ? 1.0 : 0.0;
    }
    return lit / 32.0;
}

// How much of a lamp reaches this point: the lamp's cube map holds, in every direction, the distance
// to the nearest surface (an omnidirectional shadow map); the point
// is lit where it is not farther. Five samples around the direction soften the edge.
float litByCube(samplerCube cube, int s) {
    vec3 w = (uViewToWorld * vec4(vPosV, 1.0)).xyz - uShadowLamp[s];
    float d = max(length(w), 1e-4);
    vec3 a = normalize(cross(w, abs(w.y) < 0.99 * d ? vec3(0.0, 1.0, 0.0) : vec3(1.0, 0.0, 0.0)));
    vec3 b = cross(w / d, a);
    float r = 0.012 * d, bias = 0.02 + 0.02 * d, lit = 0.0;
    vec3 taps[5] = vec3[5](vec3(0.0), a * r, -a * r, b * r, -b * r);
    for (int k = 0; k < 5; ++k) lit += d - bias <= texture(cube, w + taps[k]).r * uShadowFar[s] ? 1.0 : 0.0;
    return lit / 5.0;
}

// The shadow of light i at this point: 1 lit, 0 in shadow. Only the slots drawn this frame are
// compiled in, each with its own kind (KE_SLOTk_MAP: a sun's or a spotlight's depth map, KE_SLOTk_CUBE:
// a lamp's cube; Viewport::buildMeshShader): a lookup that is never used is not free - the software
// renderer runs every branch of a shader, and all eight made each frame ten times slower.
float shadowOf(int i, vec3 n, vec3 l) {
    int s = uLightShadow[i];
#if defined(KE_SLOT0_MAP)
    if (s == 0) return litByMap(uShadowMap0, 0, n, l);
#elif defined(KE_SLOT0_CUBE)
    if (s == 0) return litByCube(uShadowCube0, 0);
#endif
#if defined(KE_SLOT1_MAP)
    if (s == 1) return litByMap(uShadowMap1, 1, n, l);
#elif defined(KE_SLOT1_CUBE)
    if (s == 1) return litByCube(uShadowCube1, 1);
#endif
#if defined(KE_SLOT2_MAP)
    if (s == 2) return litByMap(uShadowMap2, 2, n, l);
#elif defined(KE_SLOT2_CUBE)
    if (s == 2) return litByCube(uShadowCube2, 2);
#endif
#if defined(KE_SLOT3_MAP)
    if (s == 3) return litByMap(uShadowMap3, 3, n, l);
#elif defined(KE_SLOT3_CUBE)
    if (s == 3) return litByCube(uShadowCube3, 3);
#endif
    return 1.0;
}
#else
// No light casts a shadow this frame: everything is lit, and the shadow code is left out entirely.
float shadowOf(int i, vec3 n, vec3 l) { return 1.0; }
#endif
// Colour. The colours people pick and the pictures they give are sRGB: numbers spaced for the eye, not for light.
// Light adds up in plain physical amounts, so a colour is made linear before it is lit, and what reaches the eye is
// put back into sRGB at the very end. On the way a highlight may grow brighter than a screen can show; a tone curve
// (Khronos PBR Neutral, its highlight part) folds it in softly, and every colour below it stays the colour chosen.
vec3 linearFromSrgb(vec3 c) { return pow(max(c, vec3(0.0)), vec3(2.2)); }
vec3 srgbFromLinear(vec3 c) { return pow(max(c, vec3(0.0)), vec3(1.0 / 2.2)); }
vec3 toneMapped(vec3 c) {
    const float knee = 0.8;        // below it a colour is kept as it is
    const float whitening = 0.15;  // how much a folded highlight turns towards white
    float peak = max(c.r, max(c.g, c.b));
    if (peak < knee) return c;
    float room = 1.0 - knee;
    float folded = 1.0 - room * room / (peak + room - knee);       // the peak, brought under 1 smoothly
    c *= folded / peak;
    return mix(c, vec3(folded), 1.0 - 1.0 / (whitening * (peak - folded) + 1.0));
}

// Lighting: diffuse and specular, then the scene lights or the built-in preview light.
vec3 oneLight(vec3 base, vec3 n, vec3 v, vec3 l, vec3 radiance) {
    float diff = max(dot(n, l), 0.0);
    float spec = diff > 0.0 ? pow(max(dot(n, normalize(l + v)), 0.0), 32.0) * 0.25 : 0.0;
    return (base * diff * 0.8 + vec3(spec)) * radiance;
}
vec3 sceneLights(vec3 base, vec3 n, vec3 v) {
    vec3 c = base * (0.03 + 0.04 * max(dot(n, v), 0.0)); // a faint light from everywhere: no side is black
    for (int i = 0; i < 8; ++i) {
        if (i >= uLightCount) break;
        vec3 l = -uLightDir[i];    // a sun: the same direction everywhere, never fading
        float fade = 1.0, cone = 1.0;
        if (uLightSun[i] == 0) {   // a lamp or a spotlight: from its position, fading with distance
            vec3 toLight = uLightPos[i] - vPosV;
            float d = length(toLight);
            l = toLight / max(d, 1e-5);
            float x = clamp(d / uLightRange[i], 0.0, 1.0);
            fade = (1.0 - x * x) * (1.0 - x * x);
            cone = smoothstep(uLightCosOuter[i], uLightCosInner[i], dot(-l, uLightDir[i]));
        }
        if (fade * cone > 0.0) c += oneLight(base, n, v, l, uLightColor[i]) * fade * cone * shadowOf(i, n, l);
    }
    return c;
}
// What a mirror-like surface sees: a studio around the scene - a dim sky growing lighter overhead, a dark floor, a big warm softbox up and to the left, a cool
// strip light to the right, a thin back light - in the world's directions (y up). Not the scene's own things (a reflection of those would want a ray tracer);
// it gives glass and polished parts their highlights and the look of a lit room.
vec3 studio(vec3 d) {
    vec3 sky = mix(vec3(0.045, 0.05, 0.075), vec3(0.20, 0.23, 0.32), smoothstep(0.0, 1.0, d.y));
    vec3 floorTone = mix(vec3(0.05, 0.055, 0.07), vec3(0.015, 0.017, 0.025), smoothstep(0.0, -0.8, d.y));
    vec3 c = d.y >= 0.0 ? sky : floorTone;
    c += vec3(5.0, 4.5, 3.9) * smoothstep(0.90, 0.975, dot(d, normalize(vec3(-0.45, 0.75, 0.5))));      // the key softbox
    c += vec3(2.2, 2.8, 4.0) * smoothstep(0.955, 0.985, dot(d, normalize(vec3(0.85, 0.30, -0.45))));    // the cool strip
    c += vec3(1.6, 1.7, 2.0) * smoothstep(0.975, 0.995, dot(d, normalize(vec3(-0.2, 0.35, -0.9))));     // a back light
    return c;
}
// The projector's dots, as an Intel RealSense D435's pattern: a cell of 0.6 degrees, one round dot in each at a hash of the cell, its light
// falling as 1 / d^2. Fixed to the projector, so both eyes see the same dots on a surface. Not shadowed: a face it cannot reach still gets them.
float projectorDots() {
    vec3 d = transpose(uDotsFrame) * (vPosV - uDotsOrigin);
    if (d.x <= 0.0) return 0.0;
    vec2 p = d.yz / d.x;
    if (max(abs(p.x), abs(p.y)) > uDotsTan) return 0.0;
    vec2 cell = floor(p / 0.01);
    vec2 centre = (cell + 0.25 + 0.5 * vec2(cellValue(ivec2(cell)), cellValue(ivec2(cell) + ivec2(7919, 104729)))) * 0.01;
    float r = length(p - centre) / 0.0025;                                    // a quarter of a cell: the dot's radius
    return (1.0 - smoothstep(0.5, 1.0, r)) * 2.0 / max(dot(d, d), 0.05);
}
void main() {
    vec3 n = normalize(vN);
    vec3 v = normalize(-vPosV);
    if (dot(n, v) < 0.0) n = -n;
    vec3 pattern = uTextureKind == 0 ? vec3(1.0) : surfacePattern();
    n = bumpedNormal(mappedNormal(n), pattern);
    vec3 base = linearFromSrgb(surfaceAlbedo(uVertexColor == 1 ? vColor : uColor, pattern));
    vec3 l = normalize(vec3(0.35, 0.7, 0.6));
    float diff = max(dot(n, l), 0.0);
    float fill = max(dot(n, v), 0.0);
    vec3 h = normalize(l + v);
    float spec = pow(max(dot(n, h), 0.0), 48.0) * 0.3;
    vec3 c = base * (0.04 + 0.75 * diff + 0.25 * fill) + vec3(spec); // a key light above, a soft one from the eye
    if (uLightCount > 0) c = sceneLights(base, n, v);
    if (uDots == 1) c += (base + 0.05) * projectorDots();
    if (vGloss > 0.0) { // Schlick's Fresnel over the studio: a face-on lens reflects a few percent, a rim nearly all, and the more polished, the sharper
        float cosv = max(dot(n, v), 0.0);
        float f0 = 0.04 + 0.30 * (1.0 - vGloss);
        float fresnel = f0 + (1.0 - f0) * pow(1.0 - cosv, 5.0);
        vec3 world = transpose(mat3(uView)) * reflect(-v, n);
        c += studio(normalize(world)) * fresnel * vGloss * vGloss * 2.4;
    }
    // Glass: the rim (grazing view) is brighter, the face almost clear (Schlick's Fresnel).
    float alpha = uAlpha < 1.0 ? uAlpha + (1.0 - uAlpha) * pow(1.0 - max(dot(n, v), 0.0), 4.0) : 1.0;
    if (uEmission.a > 0.0) {
        vec3 mask = uTextureKind == 2 ? pattern : vec3(1.0);
        c += linearFromSrgb(uEmission.rgb * mask) * uEmission.a;
    }
    o = vec4(srgbFromLinear(toneMapped(c)), alpha);
}
