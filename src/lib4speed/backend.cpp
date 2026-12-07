#include "backend.h"
#include <SDL3/SDL.h>

namespace lib4speed {

uint64_t windowFlagsFor(const std::string& backend)
{
    if (backend == "gl")
    {
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 3);
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
        SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
        return SDL_WINDOW_OPENGL;
    }
    if (backend == "vk")
        return SDL_WINDOW_VULKAN;
    return 0;
}

std::unique_ptr<Backend> createBackend(const std::string& backend)
{
    if (backend == "gl")
        return createOpenGLBackend();
    return nullptr;
}

} // namespace lib4speed
