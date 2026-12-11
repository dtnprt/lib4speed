/* lib4speed OpenGL 3.3 core backend. One VBO for the whole scene, one draw call per visible range, texture array for all track textures. */
#include "backend.h"

#include <SDL3/SDL.h>
#include <SDL3/SDL_opengl.h>
#include <glm/glm.hpp>
#include <glm/matrix.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <cmath>
#include <cstring>

namespace lib4speed {

namespace {

#define GL_FUNCS(X) \
    X(PFNGLGENVERTEXARRAYSPROC, glGenVertexArrays) X(PFNGLBINDVERTEXARRAYPROC, glBindVertexArray) X(PFNGLDELETEVERTEXARRAYSPROC, glDeleteVertexArrays) \
    X(PFNGLGENBUFFERSPROC, glGenBuffers) X(PFNGLBINDBUFFERPROC, glBindBuffer) X(PFNGLBUFFERDATAPROC, glBufferData) X(PFNGLBUFFERSUBDATAPROC, glBufferSubData) X(PFNGLDELETEBUFFERSPROC, glDeleteBuffers) \
    X(PFNGLENABLEVERTEXATTRIBARRAYPROC, glEnableVertexAttribArray) X(PFNGLVERTEXATTRIBPOINTERPROC, glVertexAttribPointer) \
    X(PFNGLVERTEXATTRIBIPOINTERPROC, glVertexAttribIPointer) \
    X(PFNGLCREATESHADERPROC, glCreateShader) X(PFNGLSHADERSOURCEPROC, glShaderSource) X(PFNGLCOMPILESHADERPROC, glCompileShader) \
    X(PFNGLGETSHADERIVPROC, glGetShaderiv) X(PFNGLGETSHADERINFOLOGPROC, glGetShaderInfoLog) X(PFNGLCREATEPROGRAMPROC, glCreateProgram) \
    X(PFNGLATTACHSHADERPROC, glAttachShader) X(PFNGLLINKPROGRAMPROC, glLinkProgram) X(PFNGLGETPROGRAMIVPROC, glGetProgramiv) \
    X(PFNGLGETPROGRAMINFOLOGPROC, glGetProgramInfoLog) X(PFNGLUSEPROGRAMPROC, glUseProgram) X(PFNGLDELETESHADERPROC, glDeleteShader) \
    X(PFNGLDELETEPROGRAMPROC, glDeleteProgram) X(PFNGLGETUNIFORMLOCATIONPROC, glGetUniformLocation) X(PFNGLUNIFORMMATRIX4FVPROC, glUniformMatrix4fv) \
    X(PFNGLUNIFORM1FPROC, glUniform1f) X(PFNGLUNIFORM1FVPROC, glUniform1fv) X(PFNGLUNIFORM1IPROC, glUniform1i) X(PFNGLUNIFORM3FPROC, glUniform3f) X(PFNGLUNIFORM4FPROC, glUniform4f) \
    X(PFNGLTEXIMAGE3DPROC, glTexImage3D) X(PFNGLACTIVETEXTUREPROC, glActiveTexture) X(PFNGLGENERATEMIPMAPPROC, glGenerateMipmap)

#define X(type, name) static type name##_fn = nullptr;
GL_FUNCS(X)
#undef X
#define glGenVertexArrays glGenVertexArrays_fn
#define glBindVertexArray glBindVertexArray_fn
#define glDeleteVertexArrays glDeleteVertexArrays_fn
#define glGenBuffers glGenBuffers_fn
#define glBindBuffer glBindBuffer_fn
#define glBufferData glBufferData_fn
#define glBufferSubData glBufferSubData_fn
#define glDeleteBuffers glDeleteBuffers_fn
#define glEnableVertexAttribArray glEnableVertexAttribArray_fn
#define glVertexAttribPointer glVertexAttribPointer_fn
#define glVertexAttribIPointer glVertexAttribIPointer_fn
#define glCreateShader glCreateShader_fn
#define glShaderSource glShaderSource_fn
#define glCompileShader glCompileShader_fn
#define glGetShaderiv glGetShaderiv_fn
#define glGetShaderInfoLog glGetShaderInfoLog_fn
#define glCreateProgram glCreateProgram_fn
#define glAttachShader glAttachShader_fn
#define glLinkProgram glLinkProgram_fn
#define glGetProgramiv glGetProgramiv_fn
#define glGetProgramInfoLog glGetProgramInfoLog_fn
#define glUseProgram glUseProgram_fn
#define glDeleteShader glDeleteShader_fn
#define glDeleteProgram glDeleteProgram_fn
#define glGetUniformLocation glGetUniformLocation_fn
#define glUniformMatrix4fv glUniformMatrix4fv_fn
#define glUniform1f glUniform1f_fn
#define glUniform1fv glUniform1fv_fn
#define glUniform1i glUniform1i_fn
#define glUniform3f glUniform3f_fn
#define glUniform4f glUniform4f_fn
#define glTexImage3D glTexImage3D_fn
#define glActiveTexture glActiveTexture_fn
#define glGenerateMipmap glGenerateMipmap_fn

const char* kVertexShader = R"(#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec2 aUV;
layout(location = 2) in vec4 aShade;
layout(location = 3) in vec3 aNormal;
layout(location = 4) in uint aLayer;
uniform mat4 uView;
uniform mat4 uProj;
uniform mat4 uModel;
uniform vec3 uCamPos;
uniform vec3 uEnvForward;
uniform float uEnvMode;
uniform float uEnvSign;
out vec2 vUV;
out vec4 vShade;
flat out uint vLayer;
flat out uint vFlags;
out float vDist;
out float vDepth;
out vec3 vWorldPos;
out vec3 vNormal;
out vec2 vEnvUV;
void main()
{
    vec4 world = uModel * vec4(aPos, 1.0);
    if (((aLayer >> 16) & 0x0800u) != 0u)
    {
        // lamp glow billboard: a quad facing the camera, pulled a little towards it so the lens/body does not hide it
        vec3 camRight = vec3(uView[0][0], uView[1][0], uView[2][0]);
        vec3 camUp = vec3(uView[0][1], uView[1][1], uView[2][1]);
        world.xyz += (camRight * aUV.x + camUp * aUV.y) * aNormal.x;
        world.xyz += normalize(uCamPos - world.xyz) * 0.15;
    }
    vec4 c = uView * world;
    gl_Position = uProj * c;
    vUV = aUV;
    vShade = aShade;
    vLayer = aLayer & 0xFFFFu;
    vFlags = aLayer >> 16;
    vDist = length(c.xyz);
    vWorldPos = world.xyz;
    vNormal = mat3(uModel) * aNormal;
    {
        // sphere (chrome) map coordinates per VERTEX, interpolated linearly like the original does (per pixel normals look different on big flat panels).
        // mode 1 (default): WORLD fixed environment - the reflection vector of the view ray at the surface picks the point of the mirror ball that would reflect the track
        // direction uEnvForward into it, so the reflections move when the car turns or the camera moves; mode 0: the view space normal (the reflections stick to the car with a chasing camera)
        vec3 wn = normalize(mat3(uModel) * aNormal);
        if (uEnvMode > 0.5)
        {
            vec3 vdir = normalize(world.xyz - uCamPos);
            vec3 r = reflect(vdir, wn);
            vec3 hv = r - uEnvForward;
            vec3 nb = length(hv) > 1e-3 ? normalize(hv) : vec3(0.0);
            vec3 right0 = normalize(cross(uEnvForward, vec3(0.0, 1.0, 0.0)));
            vEnvUV = vec2(0.5 + 0.5 * dot(nb, right0), 0.5 + 0.5 * nb.y);
        }
        else
        {
            vec3 nvv = normalize(mat3(uView) * wn);
            // the map is fixed to the world: turn the view space normal by the yaw between the camera and the track direction the map was made for
            // (camera along uEnvForward = exactly the plain view space lookup, which matches the original's look)
            vec3 cf = -vec3(uView[0][2], uView[1][2], uView[2][2]);
            vec2 c2 = normalize(cf.xz + vec2(1e-6)), e2 = normalize(uEnvForward.xz + vec2(1e-6));
            c2 = normalize(c2 + e2 + vec2(1e-6));   // half the angle: turning the reflected ray by theta turns the mirror normal by theta / 2
            float ca = c2.x * e2.x + c2.y * e2.y, sa = c2.x * e2.y - c2.y * e2.x;   // cos / sin of the angle from the track direction to the view direction
            nvv = vec3(nvv.x * ca - nvv.z * sa * uEnvSign, nvv.y, nvv.z * ca + nvv.x * sa * uEnvSign);
            vEnvUV = vec2(0.5 + 0.5 * nvv.x, 0.5 + 0.5 * nvv.y);
        }
    }
    vDepth = -c.z;   // distance along the view axis, what the original's fog table is indexed with
}
)";

const char* kFragmentShader = R"(#version 330 core
in vec2 vUV;
in vec4 vShade;
flat in uint vLayer;
flat in uint vFlags;
in float vDist;
in float vDepth;
in vec3 vWorldPos;
in vec3 vNormal;
in vec2 vEnvUV;
uniform vec3 uCamPos;
uniform vec3 uSkyTop;
uniform vec3 uSkyHorizon;
uniform vec3 uSkyAdd;
uniform float uSignSide;
uniform float uCarCull;   // +1: discard back faces of cars, -1: discard front faces, 0: both sides
uniform vec4 uPaint;   // rgb = paint colour of the car being drawn, w = 1 when set
uniform vec4 uFog;   // x,y unused, z = strength, w = fog scale of the track
uniform float uFogTable[64];

// original (Glide) fog table lookup: entry i belongs to w = 2^(3+i/4) / (8 - i%4); w is the depth divided by the track's fog scale
float fogAt(float depth)
{
    float x = max(depth / uFog.w, 1.0);
    float k = clamp(floor(log2(x)), 0.0, 15.0);
    float r = x / exp2(k);
    float j = r >= 1.6 ? 3.0 : (r >= 1.33333 ? 2.0 : (r >= 1.142857 ? 1.0 : 0.0));
    int i = int(4.0 * k + j);
    int i2 = min(i + 1, 63);
    float w0 = exp2(3.0 + float(i / 4)) / (8.0 - float(i % 4));
    float w1 = exp2(3.0 + float(i2 / 4)) / (8.0 - float(i2 % 4));
    return mix(uFogTable[i], uFogTable[i2], clamp((x - w0) / max(w1 - w0, 1e-3), 0.0, 1.0));
}
uniform float uPass;   // 0 = opaque pass, 1 = additive pass
uniform sampler2DArray uTex;
uniform sampler2DArray uCarTex;
uniform sampler2D uEnv;        // chrome sphere map of the track (rgb + alpha = reflection strength)
uniform float uEnvOn;
uniform float uEnvScale;
uniform float uGlassEnv;
uniform mat4 uView;
uniform vec3 uEnvTint;
uniform float uTextured;
uniform float uShade;
uniform float uShadeScale;
uniform vec4 uFogColour;
out vec4 oColour;
void main()
{
    if ((vFlags & 0x0800u) != 0u)
    {
        // lamp glow: additive radial falloff, only in the additive pass
        if (int(uPass + 0.5) != 1) discard;
        float r2 = dot(vUV, vUV);
        float g = pow(max(1.0 - r2, 0.0), 2.2) * 1.3;
        oColour = vec4(vShade.rgb * g, 1.0);
        return;
    }
    bool isCar = (vFlags & 0x4000u) != 0u;
    vec4 t = isCar ? texture(uCarTex, vec3(vUV, float(vLayer))) : (uTextured > 0.5 ? texture(uTex, vec3(vUV, float(vLayer))) : vec4(0.7, 0.7, 0.7, 1.0));
    if ((vFlags & 0x0200u) != 0u)
    {   // a particle: sprite x colour; alpha blended (pass 2) or added (pass 1, the original's flag 1: sparks, fire)
        bool add = (vFlags & 0x8000u) != 0u;
        int ppass = int(uPass + 0.5);
        if (ppass != (add ? 1 : 2)) discard;
        vec4 pc = texture(uTex, vec3(vUV, float(vLayer))) * vShade;
        float pf = clamp(fogAt(vDepth) * uFog.z, 0.0, 1.0);
        if ((vFlags & 0x2000u) != 0u)
        {   // a car shadow sprite: the base level only (the smaller mip levels mix in the white padding of the layer), fades in the fog
            vec4 sc = textureLod(uTex, vec3(vUV, float(vLayer)), 0.0) * vShade;
            oColour = vec4(sc.rgb, sc.a * (1.0 - pf));
            return;
        }
        if (pc.a < 0.004) discard;
        oColour = add ? vec4(pc.rgb * pc.a * (1.0 - pf), 1.0) : vec4(mix(pc.rgb, uFogColour.rgb, pf), pc.a);
        return;
    }
    if (!isCar && t.a < 0.5)
        discard;
    if ((vFlags & 0x40u) != 0u && (gl_FrontFacing ? uSignSide : -uSignSide) < 0.0)
        discard;   // sign faces are single-sided: the back shows the back polygon
    bool additive = (vFlags & 0x8000u) != 0u;
    bool glass = isCar && (vFlags & 0x1000u) != 0u;   // FCE triangle flag 0x2 = window glass
    if (isCar && uCarCull != 0.0 && !glass && ((uCarCull > 0.0) != gl_FrontFacing))
        discard;
    if (isCar && !glass && (t.a < 0.02 || (t.a < 0.5 && t.b > 0.25 && t.r < 0.14 && t.g < 0.14)))
        discard;   // the blue colour key of the car texture (alpha 0, rgb ~ 6/1/109; filtered edges only partly transparent): not drawn; blue lights have alpha 255 and stay
    bool skid = (vFlags & 0x100u) != 0u;     // tyre mark: dark translucent strip, alpha in the vertex colour
    bool shadow = (vFlags & 0x2000u) != 0u || skid;
    int pass = int(uPass + 0.5);
    if (pass == 0 && (additive || glass || shadow)) discard;
    if (pass == 1 && !additive) discard;
    if (pass == 2 && !(glass || shadow)) discard;
    if (skid)
    {
        oColour = vec4(0.015, 0.015, 0.015, vShade.a);
        return;
    }
    if (shadow)
    {
        // soft rounded blob: vUV runs -1..1 across the quad
        vec2 q = abs(vUV);
        float edge = pow(pow(q.x, 3.0) + pow(q.y, 3.0), 1.0 / 3.0);
        oColour = vec4(0.0, 0.0, 0.0, 0.8 * (1.0 - smoothstep(0.25, 1.0, edge)));
        return;
    }
    if (glass)
    {
        // window glass: dark interior tint plus a Fresnel weighted reflection of the sky (gradient by the reflected ray's elevation)
        vec3 n = normalize(vNormal);
        vec3 v = normalize(vWorldPos - uCamPos);
        if (dot(n, v) > 0.0) n = -n;
        vec3 r = reflect(v, n);
        // the sphere map lookup uses the model's own normal (flipping it for the Fresnel term above would mirror the lookup to the opposite side of the map)
        vec4 env = texture(uEnv, vEnvUV);
        vec3 sky = r.y > 0.0 ? mix(uSkyHorizon, uSkyTop, clamp(r.y * 2.2, 0.0, 1.0)) + uSkyAdd : vec3(0.12, 0.12, 0.10);
        float fr = pow(1.0 - clamp(dot(n, -v), 0.0, 1.0), 3.0);
        // base colour of the glass: the car texture under the window polygons (the original draws them textured, then adds the reflection); the colour key / empty texels fall back to a dark tint
        vec4 gt = texture(uCarTex, vec3(vUV, float(vLayer)));
        vec3 base = gt.a < 0.04 ? vec3(0.05, 0.07, 0.10) : gt.rgb;
        vec3 gc = mix(base, sky * 0.85, 0.30 + 0.70 * fr);
        if (uEnvOn > 0.5)
            gc = mix(base, env.rgb * uEnvTint, clamp(env.a * uGlassEnv + 0.08 * fr, 0.0, 1.0));
        if (uEnvOn > 0.5)
            gc = mix(gc, mix(uSkyHorizon, uSkyTop, 0.35) * 0.7, 0.85 * (1.0 - smoothstep(0.02, 0.12, max(env.r, max(env.g, env.b)))));   // the map has no reflection strength towards the sky: show the sky on the glass instead of the black texture
        oColour = vec4(gc, 1.0);   // opaque: the interior behind the glass is not modelled completely, the road must not shine through
        return;
    }
    vec3 c = isCar ? t.rgb * mix(uPaint.w > 0.5 ? uPaint.rgb : vShade.rgb, vec3(1.0), smoothstep(0.35, 0.95, t.a)) : t.rgb * (uShade > 0.5 ? vShade.rgb * uShadeScale : vec3(1.0));
    if (isCar && uEnvOn > 0.5 && (vFlags & 0x0400u) == 0u)
    {
        // second pass of the original: the same triangles with the chrome sphere map (coordinates from the view space normal), alpha blended with the map's alpha
        vec4 env = texture(uEnv, vEnvUV);
        c = mix(c, env.rgb * uEnvTint, clamp(env.a * uEnvScale, 0.0, 1.0));
    }
    float f = clamp(fogAt(vDepth) * uFog.z, 0.0, 1.0);
    oColour = additive ? vec4(c * 0.8 * (1.0 - f), 1.0) : vec4(mix(c, uFogColour.rgb, f), 1.0);
}
)";

const char* kOverlayVertexShader = R"(#version 330 core
uniform vec4 uRect;   // NDC x0 y0 x1 y1
out vec2 vUv;
void main()
{
    vec2 p = vec2(float(gl_VertexID & 1), float((gl_VertexID >> 1) & 1));
    vUv = vec2(p.x, 1.0 - p.y);
    gl_Position = vec4(mix(uRect.xy, uRect.zw, p), 0.0, 1.0);
}
)";
const char* kOverlayFragmentShader = R"(#version 330 core
uniform sampler2D uOverlay;
in vec2 vUv;
out vec4 outColour;
void main() { outColour = texture(uOverlay, vUv); }
)";

const char* kSpriteVertexShader = R"(#version 330 core
uniform vec4 uCorner[2];   // NDC xy xy pairs, strip order: top left, top right, bottom left, bottom right
uniform vec4 uUv;          // u0 v0 u1 v1
out vec2 vUv;
void main()
{
    vec2 p = vec2(float(gl_VertexID & 1), float((gl_VertexID >> 1) & 1));
    vUv = vec2(mix(uUv.x, uUv.z, p.x), mix(uUv.y, uUv.w, p.y));
    vec4 q = uCorner[gl_VertexID >> 1];
    gl_Position = vec4((gl_VertexID & 1) == 0 ? q.xy : q.zw, 0.0, 1.0);
}
)";
const char* kSpriteFragmentShader = R"(#version 330 core
uniform sampler2D uTex;
uniform vec4 uTint;
uniform float uPlain;
in vec2 vUv;
out vec4 outColour;
void main() { outColour = (uPlain > 0.5 ? vec4(1.0) : texture(uTex, vUv)) * uTint; }
)";

const char* kSkyVertexShader = R"(#version 330 core
out vec2 vNdc;
void main()
{
    vec2 p = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2));   // full screen triangle
    vNdc = p * 2.0 - 1.0;
    gl_Position = vec4(vNdc, 1.0, 1.0);
}
)";

/* sky dome colour per view ray: vertical piecewise gradient (base -> horizon -> top) with the base colour blending from the sun side to the opposite side by azimuth */
const char* kSkyFragmentShader = R"(#version 330 core
in vec2 vNdc;
uniform vec3 uRight;
uniform vec3 uUp;
uniform vec3 uForward;
uniform vec4 uTan;          // tan(fovY/2) * aspect, tan(fovY/2)
uniform vec3 uTop;
uniform vec3 uBaseSun;
uniform vec3 uBaseOpp;
uniform vec4 uParams;       // sun yaw (rad), azimuth span (rad), horizon fraction, 0
uniform vec3 uAdd;          // constant additive cloud term (fallback without the cloud texture)
uniform sampler2D uClouds;  // sky.fsh CLDD
uniform sampler2D uSun;     // sky.fsh SUND
uniform vec4 uSunDir;       // xyz = direction of the sun, w = tan of the sprite half size
uniform vec4 uCloud;        // x = clouds on, y = gain, z = time
uniform float uSunGain;
uniform vec4 uElev;         // base elevation (rad, negative), top elevation (rad)
out vec4 oColour;
void main()
{
    vec3 d = normalize(uForward + vNdc.x * uTan.x * uRight + vNdc.y * uTan.y * uUp);
    float elev = asin(clamp(d.y, -1.0, 1.0));
    float yaw = atan(d.x, d.z);
    float delta = abs(mod(yaw - uParams.x + 3.14159265, 6.2831853) - 3.14159265);
    vec3 base = mix(uBaseSun, uBaseOpp, clamp(delta / uParams.y, 0.0, 1.0));
    vec3 mid = base + uParams.z * (uTop - base);
    vec3 c = elev < 0.0 ? mix(mid, base, clamp(elev / uElev.x, 0.0, 1.0)) : mix(mid, uTop, clamp(elev / uElev.y, 0.0, 1.0));
    if (uCloud.x > 0.5)
    {
        // additive cloud layer: a plane over the viewer, coordinates fitted to the original's cloud vertices (game coordinates: x negated)
        vec3 dg = vec3(-d.x, d.y, d.z);
        float k = dg.y + 0.24;
        float mask = smoothstep(-0.10, 0.03, dg.y);
        if (mask > 0.0 && k > 0.05)
        {
            vec2 xz = vec2(dg.x, dg.z) / k;
            vec2 uv = vec2(482.8 * xz.x + 92.9 * xz.y + 2064.1, 52.7 * xz.x + 383.0 * xz.y + 1932.2) / 256.0 + uCloud.z * vec2(0.006, 0.0012);
            float b = 0.60 + 0.0055 * clamp(degrees(elev), -8.0, 30.0);
            c += texture(uClouds, uv).rgb * b * mask * uCloud.y;
        }
    }
    else
        c += uAdd;
    float cs = dot(d, uSunDir.xyz);
    if (uSunGain > 0.0 && cs > 0.0)
    {
        vec3 r = normalize(cross(vec3(0.0, 1.0, 0.0), uSunDir.xyz));
        vec3 u = cross(uSunDir.xyz, r);
        vec2 q = vec2(dot(d, r), dot(d, u)) / cs / uSunDir.w;
        if (abs(q.x) < 1.0 && abs(q.y) < 1.0)
        {
            vec4 sp = texture(uSun, q * 0.5 + 0.5);
            c += sp.rgb * sp.a * uSunGain;
        }
    }
    oColour = vec4(clamp(c, 0.0, 1.0), 1.0);
}
)";

// fog table of the original at Hometown (density 5), captured from nfs3hp (Glide fog table, entry i belongs to w = 2^(3+i/4) / (8 - i%4))
const float kFogTable[64] = {
    0.004f, 0.004f, 0.004f, 0.004f, 0.004f, 0.004f, 0.004f, 0.008f, 0.008f, 0.008f, 0.012f, 0.012f, 0.016f, 0.020f, 0.024f, 0.027f,
    0.031f, 0.039f, 0.043f, 0.051f, 0.067f, 0.075f, 0.086f, 0.102f, 0.125f, 0.141f, 0.165f, 0.192f, 0.235f, 0.267f, 0.302f, 0.349f,
    0.416f, 0.459f, 0.514f, 0.576f, 0.659f, 0.710f, 0.761f, 0.824f, 0.882f, 0.914f, 0.945f, 0.969f, 0.988f, 0.992f, 0.996f, 1.000f,
    1.000f, 1.000f, 1.000f, 1.000f, 1.000f, 1.000f, 1.000f, 1.000f, 1.000f, 1.000f, 1.000f, 1.000f, 1.000f, 1.000f, 1.000f, 1.000f};

struct GpuPanel { TextPanel panel; bool used = false, dirty = false; GLuint texture = 0; int w = 0, h = 0; };   // HUD / debug text panel on the GPU

class GLBackend final : public Backend {
public:
    const char* name() const override { return "OpenGL 3.3"; }

    bool init(SDL_Window* window, std::string& error) override
    {
        m_window = window;
        m_context = SDL_GL_CreateContext(window);
        if (!m_context)
        {
            error = SDL_GetError();
            return false;
        }
        SDL_GL_SetSwapInterval(1);
#define X(type, fname) fname##_fn = reinterpret_cast<type>(SDL_GL_GetProcAddress(#fname)); if (!fname##_fn) { error = "missing GL function " #fname; return false; }
        GL_FUNCS(X)
#undef X
        const GLuint vs = compile(GL_VERTEX_SHADER, kVertexShader, error);
        const GLuint fs = vs ? compile(GL_FRAGMENT_SHADER, kFragmentShader, error) : 0;
        if (!vs || !fs)
            return false;
        m_program = glCreateProgram();
        glAttachShader(m_program, vs);
        glAttachShader(m_program, fs);
        glLinkProgram(m_program);
        glDeleteShader(vs);
        glDeleteShader(fs);
        GLint ok = 0;
        glGetProgramiv(m_program, GL_LINK_STATUS, &ok);
        if (!ok)
        {
            char log[1024];
            glGetProgramInfoLog(m_program, sizeof(log), nullptr, log);
            error = log;
            return false;
        }
        {
            const GLuint svs = compile(GL_VERTEX_SHADER, kSkyVertexShader, error);
            const GLuint sfs = svs ? compile(GL_FRAGMENT_SHADER, kSkyFragmentShader, error) : 0;
            if (!svs || !sfs)
                return false;
            m_skyProgram = glCreateProgram();
            glAttachShader(m_skyProgram, svs);
            glAttachShader(m_skyProgram, sfs);
            glLinkProgram(m_skyProgram);
            glDeleteShader(svs);
            glDeleteShader(sfs);
            GLint skyOk = 0;
            glGetProgramiv(m_skyProgram, GL_LINK_STATUS, &skyOk);
            if (!skyOk)
            {
                char log[1024];
                glGetProgramInfoLog(m_skyProgram, sizeof(log), nullptr, log);
                error = log;
                return false;
            }
            glGenVertexArrays(1, &m_emptyVao);
        }
        {
            const GLuint ovs = compile(GL_VERTEX_SHADER, kOverlayVertexShader, error);
            const GLuint ofs = ovs ? compile(GL_FRAGMENT_SHADER, kOverlayFragmentShader, error) : 0;
            if (!ovs || !ofs)
                return false;
            m_overlayProgram = glCreateProgram();
            glAttachShader(m_overlayProgram, ovs);
            glAttachShader(m_overlayProgram, ofs);
            glLinkProgram(m_overlayProgram);
            {
                const GLuint svs = compile(GL_VERTEX_SHADER, kSpriteVertexShader, error);
                const GLuint sfs = svs ? compile(GL_FRAGMENT_SHADER, kSpriteFragmentShader, error) : 0;
                if (svs && sfs)
                {
                    m_spriteProgram = glCreateProgram();
                    glAttachShader(m_spriteProgram, svs);
                    glAttachShader(m_spriteProgram, sfs);
                    glLinkProgram(m_spriteProgram);
                }
            }
            glDeleteShader(ovs);
            glDeleteShader(ofs);
            glGenTextures(1, &m_overlayTexture);
        }
        m_uView = glGetUniformLocation(m_program, "uView");
        m_uProj = glGetUniformLocation(m_program, "uProj");
        m_uModel = glGetUniformLocation(m_program, "uModel");
        m_uPaint = glGetUniformLocation(m_program, "uPaint");
        m_uTex = glGetUniformLocation(m_program, "uTex");
        m_uTextured = glGetUniformLocation(m_program, "uTextured");
        m_uShade = glGetUniformLocation(m_program, "uShade");
        m_uFogColour = glGetUniformLocation(m_program, "uFogColour");
        m_uFog = glGetUniformLocation(m_program, "uFog");
        m_uSignSide = glGetUniformLocation(m_program, "uSignSide");
        m_uPass = glGetUniformLocation(m_program, "uPass");
        m_uShadeScale = glGetUniformLocation(m_program, "uShadeScale");
        SDL_Log("lib4speed GL: %s / %s", reinterpret_cast<const char*>(glGetString(GL_RENDERER)), reinterpret_cast<const char*>(glGetString(GL_VERSION)));
        return true;
    }

    bool uploadScene(const Scene& scene, std::string&) override
    {
        m_sky = scene.sky;
        m_ranges = scene.ranges;
        m_models.resize(scene.models.size());
        for (size_t i = 0; i < scene.models.size(); ++i)
            m_models[i] = glm::make_mat4(scene.models[i].data());
        if (m_models.empty())
            m_models.push_back(glm::mat4(1.f));
        glGenVertexArrays(1, &m_vao);
        glBindVertexArray(m_vao);
        glGenBuffers(1, &m_vbo);
        glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
        glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(scene.vertices.size() * sizeof(Vertex)), scene.vertices.data(), GL_STATIC_DRAW);
        const GLsizei stride = sizeof(Vertex);
        glEnableVertexAttribArray(0); glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(offsetof(Vertex, pos)));
        glEnableVertexAttribArray(1); glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(offsetof(Vertex, uv)));
        glEnableVertexAttribArray(2); glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(offsetof(Vertex, shade)));
        glEnableVertexAttribArray(3); glVertexAttribPointer(3, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(offsetof(Vertex, normal)));
        glEnableVertexAttribArray(4); glVertexAttribIPointer(4, 1, GL_UNSIGNED_INT, stride, reinterpret_cast<void*>(offsetof(Vertex, layer)));

        glGenTextures(1, &m_texture);
        glBindTexture(GL_TEXTURE_2D_ARRAY, m_texture);
        glTexImage3D(GL_TEXTURE_2D_ARRAY, 0, GL_RGBA8, GLsizei(scene.texWidth), GLsizei(scene.texHeight), GLsizei(scene.texLayers), 0, GL_RGBA,
                     GL_UNSIGNED_BYTE, scene.texels.data());
        glGenerateMipmap(GL_TEXTURE_2D_ARRAY);
        glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
        glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_WRAP_S, GL_REPEAT);
        glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_WRAP_T, GL_REPEAT);
        glGenTextures(1, &m_carTexture);
        glActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D_ARRAY, m_carTexture);
        static const uint8_t white[4] = {255, 255, 255, 255};
        if (scene.carTex.layers > 0)
            glTexImage3D(GL_TEXTURE_2D_ARRAY, 0, GL_RGBA8, GLsizei(scene.carTex.width), GLsizei(scene.carTex.height), GLsizei(scene.carTex.layers), 0, GL_RGBA, GL_UNSIGNED_BYTE,
                         scene.carTex.texels.data());
        else
            glTexImage3D(GL_TEXTURE_2D_ARRAY, 0, GL_RGBA8, 1, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, white);
        glGenerateMipmap(GL_TEXTURE_2D_ARRAY);
        glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
        glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_WRAP_S, GL_REPEAT);
        glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_WRAP_T, GL_REPEAT);
        glGenTextures(1, &m_envTexture);
        glActiveTexture(GL_TEXTURE2);
        glBindTexture(GL_TEXTURE_2D, m_envTexture);
        if (scene.carEnv.width)
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, GLsizei(scene.carEnv.width), GLsizei(scene.carEnv.height), 0, GL_RGBA, GL_UNSIGNED_BYTE, scene.carEnv.texels.data());
        else
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, white);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        m_hasEnv = scene.carEnv.width != 0;
        {
            glm::vec3 f0(scene.startForward[0], 0.f, scene.startForward[2]);   // the mirror ball is 'photographed' looking along the start direction of the track
            m_envForward = glm::length(f0) > 1e-3f ? glm::normalize(f0) : glm::vec3(0, 0, 1);
        }
        const auto uploadSimple = [&](GLuint& tex, GLenum unit, const EnvMap& map, GLint wrap, bool mip) {
            glGenTextures(1, &tex);
            glActiveTexture(unit);
            glBindTexture(GL_TEXTURE_2D, tex);
            if (map.width)
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, GLsizei(map.width), GLsizei(map.height), 0, GL_RGBA, GL_UNSIGNED_BYTE, map.texels.data());
            else
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, white);
            if (mip)
                glGenerateMipmap(GL_TEXTURE_2D);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, mip ? GL_LINEAR_MIPMAP_LINEAR : GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, wrap);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, wrap);
        };
        uploadSimple(m_cloudTexture, GL_TEXTURE3, scene.cloud, GL_REPEAT, true);
        uploadSimple(m_sunTexture, GL_TEXTURE4, scene.sun, GL_CLAMP_TO_EDGE, false);
        m_hasCloud = scene.cloud.width != 0;
        m_hasSun = scene.sun.width != 0;
        glActiveTexture(GL_TEXTURE0);
        return glGetError() == GL_NO_ERROR;
    }

    void resize(int width, int height) override { m_width = width; m_height = height; }
    void setRangeEnabled(uint32_t rangeIndex, bool enabled) override
    {
        if (rangeIndex >= m_rangeOff.size())
            m_rangeOff.resize(rangeIndex + 1, 0);
        m_rangeOff[rangeIndex] = enabled ? 0 : 1;
    }
    void setPaint(uint32_t modelIndex, const float rgb[3]) override
    {
        if (modelIndex >= m_paints.size())
            m_paints.resize(modelIndex + 1, glm::vec4(0.f));
        m_paints[modelIndex] = glm::vec4(rgb[0], rgb[1], rgb[2], 1.f);
    }
    void updateVertices(uint32_t first, const Vertex* data, uint32_t count) override
    {
        if (!m_vbo || !count) return;
        glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
        glBufferSubData(GL_ARRAY_BUFFER, GLintptr(first) * GLintptr(sizeof(Vertex)), GLsizeiptr(count) * GLsizeiptr(sizeof(Vertex)), data);
    }
    void setModelMatrix(uint32_t index, const float matrix[16]) override
    {
        if (index < m_models.size())
            m_models[index] = glm::make_mat4(matrix);
    }

    void drawFrame(const FrameParams& f) override
    {
        glViewport(0, 0, m_width, m_height);
        glClearColor(f.clearColour[0], f.clearColour[1], f.clearColour[2], f.clearColour[3]);
        glEnable(GL_DEPTH_TEST);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glDisable(GL_CULL_FACE);   // the NFS3 winding is not verified yet
        if (m_sky.valid && !f.wireframe && !SDL_getenv("L4S_FLAT_SKY"))
            drawSky(f);
        glPolygonMode(GL_FRONT_AND_BACK, f.wireframe ? GL_LINE : GL_FILL);
        glUseProgram(m_program);
        const float aspect = m_height > 0 ? float(m_width) / float(m_height) : 1.f;
        const glm::mat4 proj = glm::perspective(f.fovY, aspect, f.nearZ, f.farZ);
        glUniformMatrix4fv(m_uView, 1, GL_FALSE, f.view);
        glUniformMatrix4fv(m_uProj, 1, GL_FALSE, glm::value_ptr(proj));
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D_ARRAY, m_texture);
        glUniform1i(m_uTex, 0);
        glActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D_ARRAY, m_carTexture);
        glUniform1i(glGetUniformLocation(m_program, "uCarTex"), 1);
        glActiveTexture(GL_TEXTURE2);
        glBindTexture(GL_TEXTURE_2D, m_envTexture);
        glUniform1i(glGetUniformLocation(m_program, "uEnv"), 2);
        glUniform3f(glGetUniformLocation(m_program, "uEnvForward"), m_envForward.x, m_envForward.y, m_envForward.z);
        glUniform1f(glGetUniformLocation(m_program, "uEnvSign"), SDL_getenv("L4S_ENV_SIGN") ? float(SDL_atoi(SDL_getenv("L4S_ENV_SIGN"))) : -1.f);
        glUniform1f(glGetUniformLocation(m_program, "uEnvMode"), SDL_getenv("L4S_ENV_WORLD") ? 1.f : 0.f);
        glUniform1f(glGetUniformLocation(m_program, "uEnvOn"), (m_hasEnv && !SDL_getenv("L4S_NO_ENV")) ? 1.f : 0.f);
        glUniform1f(glGetUniformLocation(m_program, "uEnvScale"), SDL_getenv("L4S_ENV_SCALE") ? float(SDL_atoi(SDL_getenv("L4S_ENV_SCALE"))) / 100.f : 0.7f);   // body: percent of the map alpha (calibrated by eye)
        glUniform1f(glGetUniformLocation(m_program, "uGlassEnv"), SDL_getenv("L4S_GLASS_ENV") ? float(SDL_atoi(SDL_getenv("L4S_GLASS_ENV"))) / 100.f : 0.9f);
        glUniform3f(glGetUniformLocation(m_program, "uEnvTint"), 177.f / 255.f, 199.f / 255.f, 218.f / 255.f);   // vertex colour of the original's reflection pass (Hometown)
        glActiveTexture(GL_TEXTURE0);
        glUniform1f(m_uTextured, f.textured ? 1.f : 0.f);
        glUniform1f(m_uSignSide, SDL_getenv("L4S_SIGN_FLIP") ? -1.f : 1.f);
        glUniform1f(m_uShadeScale, SDL_getenv("L4S_SHADE_SCALE") ? float(SDL_atoi(SDL_getenv("L4S_SHADE_SCALE"))) / 100.f : 1.f);   // percent; 1.0 measured against the original (road matches within a few levels)
        glUniform1f(glGetUniformLocation(m_program, "uCarCull"), SDL_getenv("L4S_CAR_CULL") ? float(SDL_atoi(SDL_getenv("L4S_CAR_CULL"))) : 1.f);   // cars: no back faces (the underside polygons showed as black spikes beyond the body); 0 = both sides
        glUniform1f(m_uShade, f.vertexShade ? 1.f : 0.f);
        if (m_sky.valid)
            glUniform4f(m_uFogColour, m_sky.fog[0], m_sky.fog[1], m_sky.fog[2], 1.f);   // the HRZ fog colour, not the sky colour
        else
            glUniform4f(m_uFogColour, f.clearColour[0], f.clearColour[1], f.clearColour[2], 1.f);
        const float fogStrength = SDL_getenv("L4S_FOG") ? float(SDL_atoi(SDL_getenv("L4S_FOG"))) / 100.f : 1.f;   // percent
        glUniform4f(m_uFog, f.fogStart, f.fogEnd, fogStrength, m_sky.valid ? m_sky.fogScale : 1.f);
        glUniform1fv(glGetUniformLocation(m_program, "uFogTable"), 64, kFogTable);
        glBindVertexArray(m_vao);
        m_drawn = 0;
        const glm::vec3 cam(f.cameraPos[0], f.cameraPos[1], f.cameraPos[2]);
        // sky colours for the glass reflection
        {
            glm::vec3 top(m_sky.top[0], m_sky.top[1], m_sky.top[2]), sun(m_sky.baseSun[0], m_sky.baseSun[1], m_sky.baseSun[2]), opp(m_sky.baseOpposite[0], m_sky.baseOpposite[1], m_sky.baseOpposite[2]);
            const glm::vec3 base = (sun + opp) * 0.5f;
            const glm::vec3 horizon = base + m_sky.midFrac * (top - base);
            glUniform3f(glGetUniformLocation(m_program, "uCamPos"), f.cameraPos[0], f.cameraPos[1], f.cameraPos[2]);
            glUniform3f(glGetUniformLocation(m_program, "uSkyTop"), top.x, top.y, top.z);
            glUniform3f(glGetUniformLocation(m_program, "uSkyHorizon"), horizon.x, horizon.y, horizon.z);
            glUniform3f(glGetUniformLocation(m_program, "uSkyAdd"), m_sky.cloudAdd[0], m_sky.cloudAdd[1], m_sky.cloudAdd[2]);
        }
        for (int pass = 0; pass < 3; ++pass)
        {
            if (pass == 1)   // additive light shafts: no depth writes, add to what is there
            {
                glEnable(GL_BLEND);
                glBlendFunc(GL_ONE, GL_ONE);
                glDepthMask(GL_FALSE);
            }
            else if (pass == 2)   // car glass and shadow: ordinary alpha blending over the finished picture
            {
                glEnable(GL_BLEND);
                glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
                glDepthMask(GL_FALSE);
            }
            glUniform1f(m_uPass, float(pass));
            for (size_t ri = 0; ri < m_ranges.size(); ++ri)
            {
                const DrawRange& r = m_ranges[ri];
                if (!r.count || (ri < m_rangeOff.size() && m_rangeOff[ri]))
                    continue;
                if (!r.always && glm::distance(cam, glm::vec3(r.centre[0], r.centre[1], r.centre[2])) - r.radius > f.cullDistance)
                    continue;
                {
                    const glm::vec4 paint = r.model < m_paints.size() ? m_paints[r.model] : glm::vec4(0.f);
                    glUniform4f(m_uPaint, paint.x, paint.y, paint.z, paint.w);
                }
                glUniformMatrix4fv(m_uModel, 1, GL_FALSE, glm::value_ptr(r.model < m_models.size() ? m_models[r.model] : m_models[0]));
                glDrawArrays(GL_TRIANGLES, GLint(r.first), GLsizei(r.count));
                if (pass == 0)
                    m_drawn += r.count;
            }
        }
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
        drawSprites();
        drawOverlay();
        if (m_capture)
        {
            SDL_Log("GL: drew %u vertices, glGetError 0x%x, viewport %dx%d", m_drawn, glGetError(), m_width, m_height);
            m_capture = false;
            m_pixels.resize(size_t(m_width) * m_height * 4);
            glReadBuffer(GL_BACK);
            glPixelStorei(GL_PACK_ALIGNMENT, 1);
            glReadPixels(0, 0, m_width, m_height, GL_RGBA, GL_UNSIGNED_BYTE, m_pixels.data());
            const size_t row = size_t(m_width) * 4;
            std::vector<uint8_t> tmp(row);
            for (int y = 0; y < m_height / 2; ++y)   // GL reads bottom-up
            {
                uint8_t* a = m_pixels.data() + size_t(y) * row;
                uint8_t* b = m_pixels.data() + size_t(m_height - 1 - y) * row;
                std::memcpy(tmp.data(), a, row); std::memcpy(a, b, row); std::memcpy(b, tmp.data(), row);
            }
            m_captureW = m_width; m_captureH = m_height;
        }
        SDL_GL_SwapWindow(m_window);
    }

    void setOverlay(const std::vector<std::string>& lines) override
    {
        TextPanel p;
        p.anchor = TextPanel::TopLeft;
        p.scale = std::max(1, m_width / 1600);
        p.background = 0.66f;
        p.lines = lines;
        setDebugPanel(lines.empty() ? nullptr : &p);
    }

    uint32_t uploadSprite(int width, int height, const uint8_t* rgba) override
    {
        GLuint t = 0;
        glGenTextures(1, &t);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, t);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        return uint32_t(t);
    }

    void setSprites(const std::vector<Sprite>& sprites) override { m_sprites = sprites; }

    void drawSprites()
    {
        if (m_sprites.empty() || !m_spriteProgram || m_width <= 0 || m_height <= 0)
            return;
        glDisable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glUseProgram(m_spriteProgram);
        glBindVertexArray(m_emptyVao);
        glActiveTexture(GL_TEXTURE0);
        for (const Sprite& s : m_sprites)
        {
            const float cx = s.x + s.w * s.pivotX, cy = s.y + s.h * s.pivotY;
            const float a = s.angleDeg * 0.01745329f, ca = std::cos(a), sa = std::sin(a);
            float c[8];
            const float px[4] = {s.x, s.x + s.w, s.x, s.x + s.w}, py[4] = {s.y, s.y, s.y + s.h, s.y + s.h};
            for (int k = 0; k < 4; ++k)
            {
                const float dx = px[k] - cx, dy = py[k] - cy;
                const float rx = cx + dx * ca - dy * sa, ry = cy + dx * sa + dy * ca;   // clockwise on screen (y down)
                c[k * 2] = rx / float(m_width) * 2.f - 1.f;
                c[k * 2 + 1] = 1.f - ry / float(m_height) * 2.f;
            }
            glUniform4f(glGetUniformLocation(m_spriteProgram, "uCorner[0]"), c[0], c[1], c[2], c[3]);
            glUniform4f(glGetUniformLocation(m_spriteProgram, "uCorner[1]"), c[4], c[5], c[6], c[7]);
            glUniform4f(glGetUniformLocation(m_spriteProgram, "uUv"), s.u0, s.v0, s.u1, s.v1);
            glUniform4f(glGetUniformLocation(m_spriteProgram, "uTint"), s.rgba[0], s.rgba[1], s.rgba[2], s.rgba[3]);
            glUniform1f(glGetUniformLocation(m_spriteProgram, "uPlain"), s.tex ? 0.f : 1.f);
            glUniform1i(glGetUniformLocation(m_spriteProgram, "uTex"), 0);
            glBindTexture(GL_TEXTURE_2D, GLuint(s.tex));
            glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
        }
        glBindVertexArray(m_vao);
        glDisable(GL_BLEND);
        glEnable(GL_DEPTH_TEST);
        glUseProgram(m_program);
    }

    void setPanels(const std::vector<TextPanel>& panels) override
    {
        if (panels.size() + 1 > m_panels.size())
            m_panels.resize(panels.size() + 1);
        for (size_t i = 0; i < m_panels.size() - 1; ++i)
        {
            GpuPanel& g = m_panels[i + 1];
            if (i < panels.size())
            {
                if (!g.used || !(g.panel == panels[i])) { g.panel = panels[i]; g.dirty = true; }
                g.used = true;
            }
            else
                g.used = false;
        }
    }

    void setDebugPanel(const TextPanel* p)
    {
        if (m_panels.empty())
            m_panels.resize(1);
        GpuPanel& g = m_panels[0];
        if (!p) { g.used = false; return; }
        if (!g.used || !(g.panel == *p)) { g.panel = *p; g.dirty = true; }
        g.used = true;
    }

    void renderPanelTexture(GpuPanel& g)
    {
        g.dirty = false;
        const TextPanel& tp = g.panel;
        const int sc = std::max(1, tp.scale);
        size_t longest = 1;
        for (const auto& l : tp.lines) longest = std::max(longest, l.size());
        const int w = int(longest) * 8 * sc + 12, h = int(tp.lines.size()) * 10 * sc + 8;
        SDL_Surface* surface = SDL_CreateSurface(w, h, SDL_PIXELFORMAT_RGBA32);
        if (!surface)
            return;
        if (SDL_Renderer* r = SDL_CreateSoftwareRenderer(surface))
        {
            SDL_SetRenderDrawBlendMode(r, SDL_BLENDMODE_NONE);
            SDL_SetRenderDrawColor(r, 0, 0, 0, Uint8(255.f * tp.background));
            SDL_RenderClear(r);
            SDL_SetRenderScale(r, float(sc), float(sc));
            SDL_SetRenderDrawColor(r, Uint8(255.f * tp.colour[0]), Uint8(255.f * tp.colour[1]), Uint8(255.f * tp.colour[2]), 255);
            for (size_t i = 0; i < tp.lines.size(); ++i)
                SDL_RenderDebugText(r, 4.f, 3.f + 10.f * float(i), tp.lines[i].c_str());
            SDL_RenderPresent(r);
            SDL_DestroyRenderer(r);
        }
        if (!g.texture)
            glGenTextures(1, &g.texture);
        glBindTexture(GL_TEXTURE_2D, g.texture);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        glPixelStorei(GL_UNPACK_ROW_LENGTH, surface->pitch / 4);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, surface->pixels);
        glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        g.w = w; g.h = h;
        SDL_DestroySurface(surface);
    }

    void drawOverlay()
    {
        if (m_width <= 0 || m_height <= 0)
            return;
        bool any = false;
        for (auto& g : m_panels)
            any = any || g.used;
        if (!any)
            return;
        glDisable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glUseProgram(m_overlayProgram);
        glActiveTexture(GL_TEXTURE0);
        glBindVertexArray(m_emptyVao);
        for (auto& g : m_panels)
        {
            if (!g.used)
                continue;
            if (g.dirty)
                renderPanelTexture(g);
            if (g.w <= 0)
                continue;
            const float pw = 2.f * float(g.w) / float(m_width), ph = 2.f * float(g.h) / float(m_height), mx = 2.f * 6.f / float(m_width), my = 2.f * 6.f / float(m_height);
            float x0 = -1.f + mx, y1 = 1.f - my;
            switch (g.panel.anchor)
            {
            case TextPanel::TopLeft: break;
            case TextPanel::TopRight: x0 = 1.f - mx - pw; break;
            case TextPanel::BottomLeft: y1 = -1.f + my + ph; break;
            case TextPanel::BottomRight: x0 = 1.f - mx - pw; y1 = -1.f + my + ph; break;
            case TextPanel::TopCentre: x0 = -pw * 0.5f; break;
            case TextPanel::BottomCentre: x0 = -pw * 0.5f; y1 = -1.f + my + ph; break;
            case TextPanel::Centre: x0 = -pw * 0.5f; y1 = ph * 0.5f + 0.35f; break;   // a little above the middle (the car)
            }
            glUniform4f(glGetUniformLocation(m_overlayProgram, "uRect"), x0, y1 - ph, x0 + pw, y1);
            glBindTexture(GL_TEXTURE_2D, g.texture);
            glUniform1i(glGetUniformLocation(m_overlayProgram, "uOverlay"), 0);
            glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
        }
        glBindVertexArray(m_vao);
        glDisable(GL_BLEND);
        glEnable(GL_DEPTH_TEST);
        glUseProgram(m_program);
    }

    void drawSky(const FrameParams& f)
    {
        const glm::mat4 view = glm::make_mat4(f.view);
        const glm::mat3 rot = glm::transpose(glm::mat3(view));   // columns = world right, up, -forward
        glUseProgram(m_skyProgram);
        const auto u3 = [&](const char* name, glm::vec3 v) { glUniform3f(glGetUniformLocation(m_skyProgram, name), v.x, v.y, v.z); };
        const float tanY = std::tan(f.fovY * 0.5f), aspect = m_height > 0 ? float(m_width) / float(m_height) : 1.f;
        u3("uRight", rot[0]);
        u3("uUp", rot[1]);
        u3("uForward", -rot[2]);
        glUniform4f(glGetUniformLocation(m_skyProgram, "uTan"), tanY * aspect, tanY, 0.f, 0.f);   // vec2 uniform set through a vec4 call below
        u3("uTop", glm::vec3(m_sky.top[0], m_sky.top[1], m_sky.top[2]));
        u3("uBaseSun", glm::vec3(m_sky.baseSun[0], m_sky.baseSun[1], m_sky.baseSun[2]));
        u3("uBaseOpp", glm::vec3(m_sky.baseOpposite[0], m_sky.baseOpposite[1], m_sky.baseOpposite[2]));
        const float rad = 3.14159265f / 180.f;
        float sunYaw = m_sky.sunYawDeg;
        if (const char* e = SDL_getenv("L4S_SUN_YAW"))
            sunYaw = float(SDL_atoi(e));
        glUniform4f(glGetUniformLocation(m_skyProgram, "uParams"), sunYaw * rad, m_sky.spanDeg * rad, m_sky.midFrac, 0.f);
        u3("uAdd", glm::vec3(m_sky.cloudAdd[0], m_sky.cloudAdd[1], m_sky.cloudAdd[2]));
        glUniform4f(glGetUniformLocation(m_skyProgram, "uElev"), m_sky.baseElevationDeg * rad, m_sky.topElevationDeg * rad, 0.f, 0.f);
        {
            // clouds (additive plane, coordinates fitted to the original) and the sun sprite
            glActiveTexture(GL_TEXTURE3);
            glBindTexture(GL_TEXTURE_2D, m_cloudTexture);
            glActiveTexture(GL_TEXTURE4);
            glBindTexture(GL_TEXTURE_2D, m_sunTexture);
            glActiveTexture(GL_TEXTURE0);
            glUniform1i(glGetUniformLocation(m_skyProgram, "uClouds"), 3);
            glUniform1i(glGetUniformLocation(m_skyProgram, "uSun"), 4);
            const bool clouds = m_hasCloud && !SDL_getenv("L4S_NO_CLOUDS");
            const float cloudGain = SDL_getenv("L4S_CLOUD_GAIN") ? float(SDL_atoi(SDL_getenv("L4S_CLOUD_GAIN"))) / 100.f : 1.f;
            glUniform4f(glGetUniformLocation(m_skyProgram, "uCloud"), clouds ? 1.f : 0.f, cloudGain, float(SDL_GetTicks()) * 0.001f, 0.f);
            const float sunElev = (SDL_getenv("L4S_SUN_ELEV") ? float(SDL_atoi(SDL_getenv("L4S_SUN_ELEV"))) : m_sky.sunElevationDeg) * rad;
            const float sunYawRad = sunYaw * rad;
            const glm::vec3 sunDir(std::sin(sunYawRad) * std::cos(sunElev), std::sin(sunElev), std::cos(sunYawRad) * std::cos(sunElev));
            glUniform4f(glGetUniformLocation(m_skyProgram, "uSunDir"), sunDir.x, sunDir.y, sunDir.z, std::tan(4.5f * rad));   // half size 4.5 degrees (a guess: the disc of the sprite is about 70 % of it)
            glUniform1f(glGetUniformLocation(m_skyProgram, "uSunGain"), (m_hasSun && !SDL_getenv("L4S_NO_SUN")) ? (SDL_getenv("L4S_SUN_GAIN") ? float(SDL_atoi(SDL_getenv("L4S_SUN_GAIN"))) / 100.f : 0.85f) : 0.f);
        }
        glDisable(GL_DEPTH_TEST);
        glBindVertexArray(m_emptyVao);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        glEnable(GL_DEPTH_TEST);
        glUseProgram(m_program);
    }

    void captureNextFrame() override { m_capture = true; }
    bool readPixels(int& width, int& height, std::vector<uint8_t>& rgba) override
    {
        if (m_pixels.empty())
            return false;
        width = m_captureW; height = m_captureH; rgba = m_pixels;
        return true;
    }
    uint32_t drawnVertices() const override { return m_drawn; }

    void shutdown() override
    {
        if (m_context)
        {
            glDeleteProgram(m_program);
            glDeleteBuffers(1, &m_vbo);
            glDeleteVertexArrays(1, &m_vao);
            glDeleteTextures(1, &m_texture);
            SDL_GL_DestroyContext(m_context);
            m_context = nullptr;
        }
    }

private:
    GLuint m_overlayProgram = 0, m_overlayTexture = 0, m_spriteProgram = 0;
    std::vector<Sprite> m_sprites;
    std::vector<GpuPanel> m_panels;   // [0] = the debug overlay (F1), the rest = HUD panels
    static GLuint compile(GLenum type, const char* source, std::string& error)
    {
        const GLuint s = glCreateShader(type);
        glShaderSource(s, 1, &source, nullptr);
        glCompileShader(s);
        GLint ok = 0;
        glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
        if (!ok)
        {
            char log[1024];
            glGetShaderInfoLog(s, sizeof(log), nullptr, log);
            error = log;
            return 0;
        }
        return s;
    }

    SDL_Window* m_window = nullptr;
    SDL_GLContext m_context = nullptr;
    GLuint m_skyProgram = 0, m_emptyVao = 0;
    SkyParams m_sky;
    GLuint m_carTexture = 0, m_envTexture = 0, m_cloudTexture = 0, m_sunTexture = 0;
    bool m_hasCloud = false, m_hasSun = false;
    bool m_hasEnv = false;
    glm::vec3 m_envForward{0, 0, 1};
    GLuint m_program = 0, m_vao = 0, m_vbo = 0, m_texture = 0;
    GLint m_uView = -1, m_uProj = -1, m_uTex = -1, m_uTextured = -1, m_uShade = -1, m_uFogColour = -1, m_uFog = -1, m_uSignSide = -1, m_uPass = -1, m_uShadeScale = -1;
    std::vector<DrawRange> m_ranges;
    std::vector<glm::mat4> m_models;
    std::vector<glm::vec4> m_paints;
    std::vector<char> m_rangeOff;   // ranges switched off by the application
    GLint m_uPaint = -1;
    GLint m_uModel = -1;
    int m_width = 1, m_height = 1;
    uint32_t m_drawn = 0;
    bool m_capture = false;
    int m_captureW = 0, m_captureH = 0;
    std::vector<uint8_t> m_pixels;
};

} // namespace

std::unique_ptr<Backend> createOpenGLBackend() { return std::make_unique<GLBackend>(); }

} // namespace lib4speed
