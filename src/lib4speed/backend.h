/* lib4speed: render backend interface. The viewer and later the game integration only talk to this; OpenGL and Vulkan implement it. */
#pragma once
#include "scene.h"
#include <memory>
#include <string>
#include <vector>

struct SDL_Window;

namespace lib4speed {

struct FrameParams {
    float view[16];            // column-major world -> camera (camera looks along -z, y up, like glm::lookAt)
    float fovY = 1.0f;         // radians
    float nearZ = 0.5f, farZ = 4000.f;
    float cameraPos[3] = {0, 0, 0};
    float clearColour[4] = {0.55f, 0.68f, 0.85f, 1.f};   // sky, also the fog colour
    float fogStart = 600.f, fogEnd = 3000.f;
    float cullDistance = 3000.f;                         // blocks further away than this are skipped
    bool textured = true;
    bool vertexShade = true;
    bool wireframe = false;
};

/* a block of text drawn over the picture (HUD, debug): anchored to a screen corner or edge, with its own size and colour */
struct TextPanel {
    enum Anchor { TopLeft, TopRight, BottomLeft, BottomRight, TopCentre, BottomCentre, Centre };
    Anchor anchor = TopLeft;
    int scale = 1;                          // 1 = the 8x8 font, 2 = doubled ... (glyphs are scaled with nearest filtering)
    float colour[3] = {1.f, 1.f, 1.f};
    float background = 0.5f;                // alpha of the dark panel behind the text, 0 = none
    std::vector<std::string> lines;
    bool operator==(const TextPanel& o) const { return anchor == o.anchor && scale == o.scale && background == o.background && lines == o.lines && colour[0] == o.colour[0] && colour[1] == o.colour[1] && colour[2] == o.colour[2]; }
};

/* a textured (or plain coloured, tex = 0) rectangle in window pixels (origin top left), turned about a pivot; drawn over the 3D picture, under the text panels */
struct Sprite {
    uint32_t tex = 0;                 // from Backend::uploadSprite, 0 = plain colour
    float x = 0, y = 0, w = 0, h = 0; // rectangle in pixels
    float u0 = 0, v0 = 0, u1 = 1, v1 = 1;
    float pivotX = 0.5f, pivotY = 0.5f; // fraction of the rectangle the rotation turns about
    float angleDeg = 0;               // clockwise
    float rgba[4] = {1, 1, 1, 1};
};

class Backend {
public:
    virtual ~Backend() = default;
    virtual const char* name() const = 0;
    /* the window must have been created with the matching SDL flag (see windowFlags()) */
    virtual bool init(SDL_Window* window, std::string& error) = 0;
    virtual bool uploadScene(const Scene& scene, std::string& error) = 0;
    virtual void resize(int width, int height) = 0;
    /* sets the column-major model matrix of Scene::models[index] (cars and wheels move through this; call before drawFrame) */
    /* rewrites vertices of the uploaded scene (the tyre mark pool) */
    virtual void updateVertices(uint32_t first, const Vertex* data, uint32_t count) { (void)first; (void)data; (void)count; }
    virtual void setModelMatrix(uint32_t index, const float matrix[16]) = 0;
    /* paint colour of a car model (body and wheel models of the same car): overrides the colour baked into the vertices */
    virtual void setPaint(uint32_t modelIndex, const float rgb[3]) = 0;
    /* switches a draw range (index into Scene::ranges) on or off, e.g. the lamp glow of a car */
    virtual void setRangeEnabled(uint32_t rangeIndex, bool enabled) = 0;
    /* debug text over the picture (top left, 8x8 font with a dark panel); an empty list hides it. Re-rendered only when the text changes. */
    virtual void setOverlay(const std::vector<std::string>& lines) { (void)lines; }
    /* HUD panels (replace the previous set; re-rendered only when a panel changes) */
    virtual void setPanels(const std::vector<TextPanel>& panels) { (void)panels; }
    /* sprites (cockpit, gauges): uploadSprite returns an id > 0 (0 = failed); setSprites replaces the list drawn each frame */
    virtual uint32_t uploadSprite(int width, int height, const uint8_t* rgba) { (void)width; (void)height; (void)rgba; return 0; }
    virtual void setSprites(const std::vector<Sprite>& sprites) { (void)sprites; }
    virtual void drawFrame(const FrameParams& frame) = 0;     // draws and presents
    /* screenshots: captureNextFrame() makes the next drawFrame keep an RGBA8 top-down copy that readPixels() then returns */
    virtual void captureNextFrame() = 0;
    virtual bool readPixels(int& width, int& height, std::vector<uint8_t>& rgba) = 0;
    virtual void shutdown() = 0;
    virtual uint32_t drawnVertices() const = 0;
};

/* SDL_WINDOW_OPENGL / SDL_WINDOW_VULKAN flag of a backend ("gl", "vk") */
uint64_t windowFlagsFor(const std::string& backend);
std::unique_ptr<Backend> createBackend(const std::string& backend);   // nullptr when unknown or not built in
std::unique_ptr<Backend> createOpenGLBackend();

} // namespace lib4speed
