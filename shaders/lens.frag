// A camera's lens over the view looked through it (ViewportLens.cpp): each pixel of the window is a pixel of the camera's own
// picture, distorted - OpenCV's model, D = k1 k2 p1 p2 k3 k4 k5 k6 (src/devices/Lens.h) - so where it looks from is found by
// undistorting it (Newton's steps, the Jacobian by differences) and read from the scene drawn wider by an ideal lens.
// Image axes as OpenCV's: x right, y down. The host prepends #version 130 or #version 330 core.
in vec2 vUV;
out vec4 fragColor;
uniform sampler2D uWide;   // the scene drawn by an ideal lens of focal uFw (pixels of the window), centred
uniform float uD[8];
uniform int uFisheye;      // 1: a fisheye's angle mapping, D = k1 k2 k3 k4 (Lens.h)
uniform vec2 uSize;        // the window, pixels
uniform float uFs, uFw;    // the camera's focal length in the window's pixels; the wide drawing's
uniform float uFold;       // the ray's tangent where the lens folds back: a ray past it is the polynomial's echo, not the lens's
uniform vec2 uFrame;       // the camera's picture's half width and height on the plane z = 1, distorted: outside it the camera sees nothing

vec2 bend(vec2 p) {
    float r2 = dot(p, p);
    if (uFisheye == 1) {
        float r = sqrt(r2);
        if (r < 1e-6) return p;
        float t = atan(r), t2 = t * t;
        return p * (t * (1.0 + t2 * (uD[0] + t2 * (uD[1] + t2 * (uD[2] + t2 * uD[3])))) / r);
    }
    float f = (1.0 + r2 * (uD[0] + r2 * (uD[1] + r2 * uD[4]))) / (1.0 + r2 * (uD[5] + r2 * (uD[6] + r2 * uD[7])));
    return vec2(p.x * f + 2.0 * uD[2] * p.x * p.y + uD[3] * (r2 + 2.0 * p.x * p.x),
                p.y * f + uD[2] * (r2 + 2.0 * p.y * p.y) + 2.0 * uD[3] * p.x * p.y);
}

void main() {
    vec2 pixel = vec2(vUV.x * uSize.x, (1.0 - vUV.y) * uSize.y);   // from the top left, as an image's
    vec2 d = (pixel - 0.5 * uSize) / uFs;                           // where the lens put it, on the plane z = 1
    if (abs(d.x) > uFrame.x || abs(d.y) > uFrame.y) {               // beyond the camera's own picture: nothing it sees - and its
        fragColor = vec4(0.04, 0.045, 0.055, 1.0);                  // polynomial, fitted inside the frame, must not be stretched out there
        return;
    }
    vec2 p = d;
    for (int k = 0; k < 12; ++k) {
        vec2 e = bend(p) - d;
        const float h = 1e-3;
        vec2 jx = (bend(p + vec2(h, 0.0)) - bend(p - vec2(h, 0.0))) / (2.0 * h);
        vec2 jy = (bend(p + vec2(0.0, h)) - bend(p - vec2(0.0, h))) / (2.0 * h);
        float det = jx.x * jy.y - jy.x * jx.y;
        if (abs(det) < 1e-6) break;
        p -= vec2(jy.y * e.x - jy.x * e.y, jx.x * e.y - jx.y * e.x) / det;
    }
    vec2 source = p * uFw + 0.5 * uSize;                            // that ray in the wide drawing, pixels from the top left
    if (any(isnan(source)) || source.x < 0.0 || source.y < 0.0 || source.x > uSize.x || source.y > uSize.y || length(bend(p) - d) > 1e-3 || length(p) > uFold) {
        fragColor = vec4(0.0, 0.0, 0.0, 1.0); // no ray of the lens lands here
        return;
    }
    fragColor = vec4(texture(uWide, vec2(source.x / uSize.x, 1.0 - source.y / uSize.y)).rgb, 1.0);
}
