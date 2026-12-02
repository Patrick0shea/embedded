/*
 * Small deterministic PRNG (xorshift64*) so every run is reproducible from
 * its seed, natively and under QEMU alike.
 */
#pragma once

#include <math.h>
#include <stdint.h>

typedef struct {
    uint64_t s;
} sim_rng_t;

static inline void sim_rng_seed(sim_rng_t *r, uint64_t seed)
{
    /* splitmix64 scramble so nearby seeds give unrelated streams */
    uint64_t z = seed + 0x9E3779B97F4A7C15ull;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    r->s = (z ^ (z >> 31)) | 1u;
}

static inline uint32_t sim_rng_u32(sim_rng_t *r)
{
    r->s ^= r->s >> 12;
    r->s ^= r->s << 25;
    r->s ^= r->s >> 27;
    return (uint32_t)((r->s * 0x2545F4914F6CDD1Dull) >> 32);
}

/* uniform in [0, 1) */
static inline float sim_rng_uniform(sim_rng_t *r)
{
    return (float)(sim_rng_u32(r) >> 8) * (1.0f / 16777216.0f);
}

/* uniform in [lo, hi) */
static inline float sim_rng_range(sim_rng_t *r, float lo, float hi)
{
    return lo + (hi - lo) * sim_rng_uniform(r);
}

/* standard normal (Box-Muller) */
static inline float sim_rng_gauss(sim_rng_t *r)
{
    float u1 = sim_rng_uniform(r);
    const float u2 = sim_rng_uniform(r);
    if (u1 < 1e-7f)
        u1 = 1e-7f;
    return sqrtf(-2.0f * logf(u1)) * cosf(6.2831853f * u2);
}
