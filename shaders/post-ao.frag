// Ambient occlusion in screen space, at half size: how much of the hemisphere above a point is blocked by what the depth buffer holds around it.
// The point comes back from the depth by the inverse of the projection, its normal from the depths beside it, twelve samples turned by a per-pixel noise
// (a hash of the pixel - the blur pass takes the noise out; the interleaved gradient noise made diagonal stripes that showed as a dashed line along a crease seen at a low angle) and spread on a radius that grows with the distance: the same look at a wrist and at a table.
in vec2 vUV;
out vec4 o;
uniform sampler2D uDepth;
uniform mat4 uProj, uInvProj;
uniform vec2 uTexel;     // of the depth, in uv
uniform float uRadius;   // of the hemisphere, as a share of the point's distance
uniform float uStrength;
vec3 viewPos(vec2 uv) {
    float d = texture(uDepth, uv).r;
    vec4 h = uInvProj * vec4(uv * 2.0 - 1.0, d * 2.0 - 1.0, 1.0);
    return h.xyz / h.w;
}
float gradientNoise(vec2 p) { vec3 q = fract(vec3(p.xyx) * 0.1031); q += dot(q, q.yzx + 33.33); return fract((q.x + q.y) * q.z); }
void main() {
    float d = texture(uDepth, vUV).r;
    if (d >= 1.0) { o = vec4(1.0); return; } // the sky occludes nothing
    vec3 p = viewPos(vUV);
    vec3 px1 = viewPos(vUV + vec2(uTexel.x, 0.0)), px0 = viewPos(vUV - vec2(uTexel.x, 0.0));
    vec3 py1 = viewPos(vUV + vec2(0.0, uTexel.y)), py0 = viewPos(vUV - vec2(0.0, uTexel.y));
    vec3 dx = abs(px1.z - p.z) < abs(p.z - px0.z) ? px1 - p : p - px0; // the nearer side: an edge does not smear the normal
    vec3 dy = abs(py1.z - p.z) < abs(p.z - py0.z) ? py1 - p : p - py0;
    vec3 n = normalize(cross(dx, dy));
    if (dot(n, -p) < 0.0) n = -n;
    vec3 t = normalize(cross(n, abs(n.y) < 0.9 ? vec3(0.0, 1.0, 0.0) : vec3(1.0, 0.0, 0.0)));
    vec3 b = cross(n, t);
    float radius = max(uRadius * -p.z, 0.02);
    float turn = 6.2831853 * gradientNoise(gl_FragCoord.xy);
    float blocked = 0.0;
    for (int i = 0; i < 12; ++i) {
        float r = (float(i) + 0.5) / 12.0;
        float a = turn + 2.3999632 * float(i);
        vec3 dir = t * (cos(a) * sqrt(r)) + b * (sin(a) * sqrt(r)) + n * sqrt(1.0 - r);
        vec3 sp = p + dir * (radius * mix(0.25, 1.0, r));
        vec4 q = uProj * vec4(sp, 1.0);
        vec2 uv = q.xy / q.w * 0.5 + 0.5;
        float seen = viewPos(uv).z;                                 // the surface in that direction, view z (negative ahead)
        float inRange = smoothstep(0.0, 1.0, radius / max(abs(p.z - seen), 1e-4)); // a wall far in front of the point does not shade it
        blocked += (seen >= sp.z + 0.02 * radius ? 1.0 : 0.0) * inRange;
    }
    o = vec4(vec3(clamp(1.0 - uStrength * blocked / 12.0, 0.0, 1.0)), 1.0);
}
