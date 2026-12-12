#pragma once
// The desktop OpenGL names the view asks for that OpenGL ES 3 has not (Android), by the same numbers: there the driver
// refuses the call and the view goes on without it - no GPU time of the post passes, the surface's own multisampling.
#ifndef GL_TIME_ELAPSED
#define GL_TIME_ELAPSED 0x88BF
#endif
#ifndef GL_MULTISAMPLE
#define GL_MULTISAMPLE 0x809D
#endif
