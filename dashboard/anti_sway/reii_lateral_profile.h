#ifndef REII_LATERAL_PROFILE_H
#define REII_LATERAL_PROFILE_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { REII_ZVD_IMPULSES = 3 };

/* The decoded REII-DASH-1 MOVE.zvd object. */
typedef struct {
    double weights[REII_ZVD_IMPULSES];
    double delays_s[REII_ZVD_IMPULSES];
    double length_m;
    double damping;
} reii_zvd_t;

typedef struct {
    double start_m;
    double target_m;
    double distance_m;
    double signed_acceleration_mps2;
    double signed_peak_speed_mps;
    double ramp_time_s;
    double decel_start_s;
    double base_duration_s;
    double duration_s;
    double weights[REII_ZVD_IMPULSES];
    double delays_s[REII_ZVD_IMPULSES];
    unsigned impulse_count;
} reii_lateral_profile_t;

typedef struct {
    double position_m;
    double velocity_mps;
    double acceleration_mps2;
    bool reference_finished;
} reii_lateral_reference_t;

/* Prepare a rest-to-rest move. Pass NULL for an ordinary unshaped move.
 * The caller supplies the actual referenced start and locally approved limits.
 * A failed init invalidates the profile. A stationary move has zero duration.
 */
bool reii_lateral_profile_init(reii_lateral_profile_t *profile,
                               double start_m, double target_m,
                               double speed_mps, double acceleration_mps2,
                               const reii_zvd_t *zvd);

/* After successful init, sample using elapsed seconds from a monotonic
 * controller clock. Read the sample only on success. reference_finished marks
 * the end of the scheduled reference. Confirm completion with drive feedback.
 */
bool reii_lateral_profile_sample(const reii_lateral_profile_t *profile,
                                 double elapsed_s,
                                 reii_lateral_reference_t *sample);

#ifdef __cplusplus
}
#endif

#endif
