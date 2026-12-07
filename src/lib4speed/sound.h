/* lib4speed: sound. A procedural engine/tyre/wind/impact synthesiser (no original assets, so the engine stays free of EA data); sample based sound can replace it behind the same SoundParams. */
#pragma once
#include <atomic>
#include <cstdint>

struct SDL_AudioStream;

namespace lib4speed {

struct SoundParams {
    float rpm = 900.f, redline = 6000.f;
    float throttle = 0.f;       // 0..1 (load)
    float speed = 0.f;          // m/s
    float tyreSlide = 0.f;      // 0..1 squeal strength
    float impact = 0.f;         // m/s of a new wall hit (one-shot)
    bool airborne = false;
    int cylinders = 8;
    float master = 0.6f;
};

class SoundEngine {
public:
    bool init();
    void shutdown();
    void set(const SoundParams& p);   // call every frame
    void setMuted(bool m) { m_muted = m; }
    bool muted() const { return m_muted; }
    bool active() const { return m_stream != nullptr; }
    static void callback(void* user, SDL_AudioStream* stream, int additional, int total);

private:
    void render(float* out, int frames);
    SDL_AudioStream* m_stream = nullptr;
    std::atomic<bool> m_muted{false};
    // parameters (written by the main thread, read by the audio thread; plain floats are fine for a smooth synth)
    std::atomic<float> m_rpm{900.f}, m_throttle{0.f}, m_speed{0.f}, m_slide{0.f}, m_master{0.6f}, m_redline{6000.f};
    std::atomic<float> m_impactPending{0.f};
    std::atomic<int> m_cyl{8};
    std::atomic<bool> m_air{false};
    // synth state
    double m_phase = 0.0, m_rpmSmooth = 900.0, m_thr = 0.0, m_slideSmooth = 0.0, m_speedSmooth = 0.0;
    float m_burble = 0.f, m_lp1 = 0.f, m_lp2 = 0.f, m_noiseLp = 0.f, m_squealPhase = 0.f, m_impactEnv = 0.f, m_impactPhase = 0.f;
    uint32_t m_rng = 12345u;
    float noise() { m_rng = m_rng * 1664525u + 1013904223u; return float(int32_t(m_rng)) * (1.f / 2147483648.f); }
};

} // namespace lib4speed
