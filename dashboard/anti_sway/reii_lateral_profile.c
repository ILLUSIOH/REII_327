#include "reii_lateral_profile.h"

#include <math.h>
#include <stddef.h>

static const double pi = 3.14159265358979323846;
static const double gravity_mps2 = 9.81;
static const double shaper_tolerance = 1e-6;
/* Match the current dashboard simulator's delay bound. */
static const double max_shaper_delay_s = 10.0;

static bool init_shaper(reii_lateral_profile_t *profile, const reii_zvd_t *zvd)
{
    if (zvd == NULL) {
        profile->weights[0] = 1.0;
        profile->impulse_count = 1;
        return true;
    }

    const double length_m = zvd->length_m;
    const double damping = zvd->damping;
    const double half_delay_s = zvd->delays_s[1];
    const double full_delay_s = zvd->delays_s[2];
    if (!isfinite(length_m) || length_m <= 0.0 ||
        !(damping >= 0.0 && damping < 1.0) || zvd->delays_s[0] != 0.0 ||
        !(0.0 < half_delay_s && half_delay_s < full_delay_s &&
          full_delay_s <= max_shaper_delay_s)) {
        return false;
    }

    const double damped_frequency_factor = sqrt(1.0 - damping * damping);
    const double half_period_s = pi * sqrt(length_m / gravity_mps2) /
                                 damped_frequency_factor;
    if (!isfinite(half_period_s) || half_period_s <= 0.0 ||
        fabs(half_delay_s / half_period_s - 1.0) > shaper_tolerance ||
        fabs(full_delay_s / (2.0 * half_period_s) - 1.0) > shaper_tolerance) {
        return false;
    }

    const double k = exp(-damping * pi / damped_frequency_factor);
    const double denominator = (1.0 + k) * (1.0 + k);
    const double expected_weights[REII_ZVD_IMPULSES] = {
        1.0 / denominator, 2.0 * k / denominator, k * k / denominator
    };
    double gain = 0.0;
    for (unsigned i = 0; i < REII_ZVD_IMPULSES; ++i) {
        const double weight = zvd->weights[i];
        if (!(weight > 0.0 && fabs(weight - expected_weights[i]) <= shaper_tolerance)) {
            return false;
        }
        gain += weight;
    }
    if (fabs(gain - 1.0) > shaper_tolerance) {
        return false;
    }

    /* Normalize small rounding errors in the decoded payload. */
    for (unsigned i = 0; i < REII_ZVD_IMPULSES; ++i) {
        profile->weights[i] = zvd->weights[i] / gain;
        profile->delays_s[i] = zvd->delays_s[i];
    }
    profile->impulse_count = REII_ZVD_IMPULSES;
    return true;
}

bool reii_lateral_profile_init(reii_lateral_profile_t *profile,
                               double start_m, double target_m,
                               double speed_mps, double acceleration_mps2,
                               const reii_zvd_t *zvd)
{
    if (profile == NULL) {
        return false;
    }
    *profile = (reii_lateral_profile_t){0};
    if (!isfinite(start_m) || !isfinite(target_m) ||
        !isfinite(speed_mps) || speed_mps <= 0.0 ||
        !isfinite(acceleration_mps2) || acceleration_mps2 <= 0.0) {
        return false;
    }

    reii_lateral_profile_t next = {.start_m = start_m, .target_m = target_m};
    next.distance_m = target_m - start_m;
    const double travel_m = fabs(next.distance_m);
    if (!isfinite(travel_m) || !init_shaper(&next, zvd)) {
        return false;
    }

    if (travel_m > 0.0) {
        /* An acceleration-limited short move has zero cruise time. */
        const double ramp_time_s = fmin(speed_mps / acceleration_mps2,
                                       sqrt(travel_m / acceleration_mps2));
        const double peak_speed_mps = acceleration_mps2 * ramp_time_s;
        const double ramps_distance_m = peak_speed_mps * ramp_time_s;
        if (!(0.0 < peak_speed_mps && isfinite(peak_speed_mps) &&
              0.0 < ramps_distance_m && isfinite(ramps_distance_m))) {
            return false;
        }

        const double cruise_time_s = fmax(0.0, travel_m - ramps_distance_m) / peak_speed_mps;
        const double added_delay_s = next.delays_s[next.impulse_count - 1];
        next.ramp_time_s = ramp_time_s;
        next.decel_start_s = ramp_time_s + cruise_time_s;
        next.base_duration_s = next.decel_start_s + ramp_time_s;
        next.duration_s = next.base_duration_s + added_delay_s;
        if (!isfinite(next.duration_s) || next.base_duration_s <= next.decel_start_s ||
            next.duration_s <= added_delay_s ||
            (added_delay_s > 0.0 && next.duration_s <= next.base_duration_s)) {
            return false;
        }
        next.signed_acceleration_mps2 = copysign(acceleration_mps2, next.distance_m);
        next.signed_peak_speed_mps = copysign(peak_speed_mps, next.distance_m);
    }

    *profile = next;
    return true;
}

static void add_delayed_reference(const reii_lateral_profile_t *profile,
                                  double t, double weight, reii_lateral_reference_t *sample)
{
    if (t < 0.0) {
        return;
    }
    const double ramp = profile->ramp_time_s;
    const double acceleration = profile->signed_acceleration_mps2;
    const double peak_speed = profile->signed_peak_speed_mps;
    double displacement = profile->distance_m;
    double velocity = 0.0;
    double accel = 0.0;
    if (t < ramp) {
        velocity = acceleration * t;
        displacement = 0.5 * velocity * t;
        accel = acceleration;
    } else if (t < profile->decel_start_s) {
        velocity = peak_speed;
        displacement = peak_speed * (t - 0.5 * ramp);
    } else if (t < profile->base_duration_s) {
        const double remaining_s = profile->base_duration_s - t;
        velocity = acceleration * remaining_s;
        displacement -= 0.5 * velocity * remaining_s;
        accel = -acceleration;
    }

    sample->position_m += weight * displacement;
    sample->velocity_mps += weight * velocity;
    sample->acceleration_mps2 += weight * accel;
}

bool reii_lateral_profile_sample(const reii_lateral_profile_t *profile,
                                 double elapsed_s,
                                 reii_lateral_reference_t *sample)
{
    if (profile == NULL || sample == NULL ||
        (profile->impulse_count != 1 && profile->impulse_count != REII_ZVD_IMPULSES) ||
        !isfinite(elapsed_s) || elapsed_s < 0.0) {
        return false;
    }

    if (elapsed_s >= profile->duration_s) {
        *sample = (reii_lateral_reference_t){
            .position_m = profile->target_m, .reference_finished = true
        };
        return true;
    }

    reii_lateral_reference_t next = {0};
    for (unsigned i = 0; i < profile->impulse_count; ++i) {
        add_delayed_reference(profile, elapsed_s - profile->delays_s[i], profile->weights[i], &next);
    }
    /* Each impulse contributes relative displacement. Clamp roundoff at the endpoints. */
    const double low = fmin(profile->start_m, profile->target_m);
    const double high = fmax(profile->start_m, profile->target_m);
    next.position_m = fmin(high, fmax(low, profile->start_m + next.position_m));
    *sample = next;
    return true;
}
