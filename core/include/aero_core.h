/*
 * aero_core.h - Active aero supervisory state machine (portable C99 core).
 *
 * PRELIMINARY / PLACEHOLDER SOFTWARE. Not validated, not vehicle-ready.
 * An HDF *command* is never treated as proof of an HDF *position*.
 *
 * Portability rules for this core (so it can move to ESP32-S3 / ESP-IDF):
 *   - no dynamic allocation, no stdio, no OS / RTOS / wall-clock calls
 *   - all time is injected as monotonic milliseconds (uint32_t)
 *   - all hardware I/O (CAN, actuators, switches) lives outside the core
 *
 * State names mirror the COPoP flowchart dated 2026-10-28.
 */
#ifndef AERO_CORE_H
#define AERO_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AERO_CORE_VERSION 3u /* 3: distance/GPS DRS zones (decision kr27-01ZONE-dec) */
#define AERO_MAX_CHANNELS 4u
#define AERO_TBD_MS UINT32_MAX /* unset timing parameter */
/* Unset float parameters are NaN; see aero_config_init_tbd(). */

/* ---------------------------------------------------------------- states */
typedef enum {
    AERO_STATE_POWER_ON_INIT = 0,
    AERO_STATE_SERVICE_CALIBRATION,
    AERO_STATE_WAIT_FOR_VALID_INPUTS,
    AERO_STATE_HIGH_DOWNFORCE,
    AERO_STATE_REDUCED_DRAG,
    AERO_STATE_INTERMEDIATE_VARIABLE_AERO, /* feature-gated; unreachable in Phase 1 */
    AERO_STATE_INHIBITED,
    AERO_STATE_COMMANDED_FALLBACK,
    AERO_STATE_COUNT
} aero_state_t;

typedef enum {
    AERO_TARGET_NONE = 0, /* no position commanded (outputs not driven) */
    AERO_TARGET_HDF,
    AERO_TARGET_LD
} aero_target_t;

/* Why the supervisor is where it is. Every tick reports exactly one. */
typedef enum {
    AERO_REASON_NONE = 0,
    AERO_REASON_CONFIG_INCOMPLETE,
    AERO_REASON_BOOT_COMPLETE,
    AERO_REASON_SERVICE_ENTER,
    AERO_REASON_SERVICE_ACTIVE,
    AERO_REASON_SERVICE_EXIT,
    AERO_REASON_WAITING_FOR_INPUTS,
    AERO_REASON_INPUTS_STABILIZING,
    AERO_REASON_INPUTS_VALID,
    AERO_REASON_REQUIRED_INPUT_INVALID,
    AERO_REASON_MANUAL_INHIBIT,
    AERO_REASON_INHIBIT_CLEARED,
    AERO_REASON_ACTUATOR_SUPPLY_LOST,
    AERO_REASON_CAN_BUS_SILENT,
    AERO_REASON_LATCHED_FAULT,
    AERO_REASON_FAULT_RECOVERING,
    AERO_REASON_FAULT_RECOVERED,
    AERO_REASON_STABILITY_BRAKING,
    AERO_REASON_STABILITY_STEERING,
    AERO_REASON_STABILITY_YAW,
    AERO_REASON_STABILITY_LAT_ACCEL,
    AERO_REASON_LD_DEBOUNCING,
    AERO_REASON_LD_ELIGIBLE,
    AERO_REASON_LD_CONDITIONS_LOST,
    AERO_REASON_HDF_DEFAULT,
    /* DRS zones (kr27-01ZONE-dec). Appended so earlier reason numbers stay the same in logs and telemetry. */
    AERO_REASON_ZONE_DEBOUNCING,  /* inside a DRS zone, zone gates hold, confirming */
    AERO_REASON_ZONE_ELIGIBLE,    /* LD opened inside a DRS zone */
    AERO_REASON_HDF_OUTSIDE_ZONE, /* zone mode active, not inside a DRS zone */
    AERO_REASON_COUNT
} aero_reason_t;

/* ------------------------------------------------------------- signals */
typedef enum {
    AERO_SIG_SPEED = 0,  /* vehicle speed, m/s */
    AERO_SIG_THROTTLE,   /* accelerator pedal, 0..1 */
    AERO_SIG_BRAKE,      /* brake pressure, bar */
    AERO_SIG_STEERING,   /* steering angle, rad */
    AERO_SIG_YAW_RATE,   /* rad/s */
    AERO_SIG_LAT_ACCEL,  /* m/s^2 */
    AERO_SIG_COUNT
} aero_signal_id_t;

typedef enum {
    AERO_SIGSTAT_NEVER_RECEIVED = 0,
    AERO_SIGSTAT_FRESH_VALID,
    AERO_SIGSTAT_FRESH_IMPLAUSIBLE,
    AERO_SIGSTAT_STALE,
    AERO_SIGSTAT_SOURCE_INVALID
} aero_signal_status_t;

typedef struct {
    float value;
    uint32_t timestamp_ms; /* receive time, same monotonic clock as tick */
    bool received;         /* false = never received (NOT the same as 0.0) */
    bool source_valid;     /* sender's own validity flag */
} aero_signal_sample_t;

/* ------------------------------------------------------------ DRS zones */
/*
 * Distance / GPS DRS zones (decision kr27-01ZONE-dec). The track position estimate and the
 * zone map live OUTSIDE the core (position estimator on the MCU, map from the
 * course layout or a logged lap); the core only receives "inside a zone or not"
 * plus whether the position is trustworthy. A zone only PERMITS opening; it
 * never forces LD and never closes it (no pre-close). Closing stays with the
 * braking / stability thresholds and the hold conditions.
 */
typedef struct {
    bool received;        /* false = never received */
    bool position_valid;  /* estimator's own validity (GPS fix, distance sync) */
    bool in_zone;         /* current position inside a DRS zone */
    uint32_t timestamp_ms;/* time of this estimate, same monotonic clock as tick */
} aero_zone_input_t;

typedef enum {
    AERO_ZONE_DISABLED = 0,       /* zone mode off in the config: reactive thresholds only */
    AERO_ZONE_ACTIVE,             /* valid, fresh position: DRS opens only inside zones */
    AERO_ZONE_FALLBACK_NO_POSITION,/* never received or estimator says invalid: reactive fallback */
    AERO_ZONE_FALLBACK_STALE      /* estimate older than zone_input_timeout_ms: reactive fallback */
} aero_zone_status_t;

/* -------------------------------------------------------------- channels */
typedef enum {
    AERO_CH_FRONT_LEFT = 0,
    AERO_CH_FRONT_RIGHT,
    AERO_CH_REAR_MAIN,
    AERO_CH_REAR_AUX /* only when channel_count == 4 */
} aero_channel_id_t;

typedef enum {
    AERO_POS_NOT_COMMANDED = 0,
    AERO_POS_REQUESTED,   /* command issued this tick */
    AERO_POS_IN_MOTION,   /* within motion window, not yet at target */
    AERO_POS_CONFIRMED,   /* output sensor within tolerance AND end switch pressed (if installed) */
    AERO_POS_UNCONFIRMED, /* window expired, or no trustworthy evidence */
    AERO_POS_UNKNOWN      /* output sensor unavailable */
} aero_pos_status_t;

/* Feedback per channel, supplied by the actuator adapter (or simulator). */
typedef struct {
    float measured_output_deg; /* INDEPENDENT element/output sensor, not motor encoder */
    bool output_sensor_ok;
    bool comms_ok;             /* actuator controller responding */
    /* End-of-travel limit switches, already converted to "pressed" by the
     * adapter (NO/NC wiring polarity is the adapter's job). Ignored when the
     * switch is not installed in the config. */
    bool limit_hdf_pressed;    /* switch at the HDF end of travel */
    bool limit_ld_pressed;     /* switch at the LD end of travel */
} aero_channel_feedback_t;

/* Limit-switch cross-check against the output sensor, per channel. */
typedef enum {
    AERO_LS_OK = 0,
    AERO_LS_BOTH_PRESSED,       /* HDF and LD switches pressed at once */
    AERO_LS_PRESSED_AWAY,       /* switch pressed, output sensor far from that end */
    AERO_LS_NOT_PRESSED_AT_END  /* output sensor at an end, its switch not pressed */
} aero_ls_check_t;

/* ---------------------------------------------------------------- faults */
/* Bit flags. RECOVERABLE faults may auto-clear; LATCHED ones need a reset. */
#define AERO_FAULT_CAN_BUS_SILENT      (1u << 0) /* recoverable */
#define AERO_FAULT_ACTUATOR_SUPPLY     (1u << 1) /* latched */
#define AERO_FAULT_ACTUATOR_COMMS      (1u << 2) /* latched */
#define AERO_FAULT_OUTPUT_SENSOR       (1u << 3) /* latched */
#define AERO_FAULT_MOTION_TIMEOUT      (1u << 4) /* latched */
#define AERO_FAULT_LIMIT_SWITCH        (1u << 5) /* latched; cause per channel in ls_fault_cause */
#define AERO_FAULT_RECOVERABLE_MASK    (AERO_FAULT_CAN_BUS_SILENT)
#define AERO_FAULT_LATCHING_MASK       (AERO_FAULT_ACTUATOR_SUPPLY | AERO_FAULT_ACTUATOR_COMMS | \
                                        AERO_FAULT_OUTPUT_SENSOR | AERO_FAULT_MOTION_TIMEOUT | \
                                        AERO_FAULT_LIMIT_SWITCH)

/* Inhibit flags: bit 0 = manual switch, bits 1.. = required signal i invalid. */
#define AERO_INHIBIT_MANUAL            (1u << 0)
#define AERO_INHIBIT_SIGNAL(sig)       (1u << (1u + (uint32_t)(sig)))

/* ---------------------------------------------------------------- config */
/*
 * Every field starts as TBD (NaN / AERO_TBD_MS). aero_init() refuses to leave
 * POWER_ON_INIT until every required field is set. Real values must come from
 * approved team decisions; simulation values live in a separate, clearly
 * labeled sim-only config file.
 */
typedef struct {
    /* signal validation */
    bool signal_required[AERO_SIG_COUNT];
    uint32_t signal_timeout_ms[AERO_SIG_COUNT];
    float signal_min[AERO_SIG_COUNT];
    float signal_max[AERO_SIG_COUNT];
    uint32_t can_bus_timeout_ms;      /* no frames at all for this long = bus silent */
    uint32_t inputs_stable_ms;        /* WAIT -> HDF stabilization window */
    uint32_t fault_recovery_stable_ms;/* recoverable fault must stay clear this long */

    /* LD eligibility (entry thresholds stricter than exit = hysteresis) */
    float ld_entry_speed_mps;
    float ld_exit_speed_mps;
    float ld_entry_throttle;
    float ld_exit_throttle;
    uint32_t ld_entry_debounce_ms;

    /* stability demand -> immediate HDF */
    float hdf_brake_bar;
    float hdf_steering_rad;
    float hdf_yaw_rate_rps;
    float hdf_lat_accel_mps2;

    /* actuator channels */
    uint8_t channel_count;            /* 3 or 4 */
    float hdf_position_deg[AERO_MAX_CHANNELS];
    float ld_position_deg[AERO_MAX_CHANNELS];
    float position_tolerance_deg;
    uint32_t motion_timeout_ms;

    /* End-of-travel limit switches. The HDF / LD command positions above are
     * taken to be the ends of travel the switches sit at. A switch must read
     * pressed when the output sensor is within ls_expect_pressed_deg of its
     * end, and released when farther than ls_expect_released_deg (between the
     * two either is fine). A mismatch lasting ls_debounce_ms latches a fault. */
    bool ls_hdf_installed[AERO_MAX_CHANNELS];
    bool ls_ld_installed[AERO_MAX_CHANNELS];
    float ls_expect_pressed_deg;
    float ls_expect_released_deg;
    uint32_t ls_debounce_ms;

    bool variable_aero_enabled;       /* must stay false until approved */

    /* DRS zones (kr27-01ZONE-dec). With zone_mode_enabled and a valid, fresh position, DRS
     * may open only inside a zone, when the zone gates hold for
     * zone_entry_debounce_ms. The zone gates can open earlier on corner exit
     * than the reactive gates (lower speed, some lateral g) but must sit
     * inside the HDF stability limits. An LD period opened in a zone is held
     * with the zone exit thresholds. Without a valid position the supervisor
     * falls back to the reactive ld_entry_* gates and ld_entry_debounce_ms
     * (the long delay). All TBD until the team approves values. */
    bool zone_mode_enabled;
    uint32_t zone_input_timeout_ms;
    float zone_entry_speed_mps;
    float zone_exit_speed_mps;
    float zone_entry_throttle;
    float zone_exit_throttle;
    float zone_entry_max_lat_accel_mps2;
    float zone_entry_max_steering_rad;
    float zone_entry_max_yaw_rate_rps;
    uint32_t zone_entry_debounce_ms;
} aero_config_t;

/* --------------------------------------------------------------- inputs */
typedef struct {
    aero_signal_sample_t signal[AERO_SIG_COUNT];
    uint32_t can_last_rx_ms;          /* time of last frame of any kind */
    bool can_ever_rx;

    bool manual_inhibit;              /* driver switch, read as a digital input */
    bool actuator_supply_good;        /* actuator branch power present */
    bool service_request;             /* only honored in POWER_ON_INIT */
    bool service_exit;
    bool fault_reset_request;         /* deliberate reset of latched faults */

    aero_channel_feedback_t channel[AERO_MAX_CHANNELS];
    aero_zone_input_t zone;           /* DRS zone estimate (kr27-01ZONE-dec) */
} aero_inputs_t;

/* --------------------------------------------------------------- outputs */
typedef struct {
    uint32_t timestamp_ms;
    aero_state_t state;
    aero_state_t previous_state;
    aero_reason_t reason;
    aero_target_t target;
    bool command_enabled;             /* false = adapters must not drive actuators */
    float channel_command_deg[AERO_MAX_CHANNELS];
    aero_pos_status_t channel_status[AERO_MAX_CHANNELS];
    bool output_confirmed;            /* ALL channels CONFIRMED at target */
    uint32_t inhibit_flags;
    uint32_t active_faults;           /* conditions present right now */
    uint32_t latched_faults;          /* stay set until a valid reset */
    uint8_t ls_check[AERO_MAX_CHANNELS];      /* aero_ls_check_t, this tick (not debounced) */
    uint8_t ls_fault_cause[AERO_MAX_CHANNELS];/* aero_ls_check_t that latched LIMIT_SWITCH */
    uint8_t signal_status[AERO_SIG_COUNT]; /* aero_signal_status_t */
    uint32_t transition_count;
    uint32_t state_entered_ms;
    uint8_t zone_status;              /* aero_zone_status_t */
    bool ld_via_zone;                 /* current LD period was opened inside a DRS zone */
} aero_output_t;

/* ----------------------------------------------------------- supervisor */
typedef struct {
    aero_config_t cfg;
    bool cfg_valid;
    aero_output_t out;

    uint32_t inputs_valid_since_ms;
    bool inputs_valid_timing;
    uint32_t ld_eligible_since_ms;
    bool ld_eligible_timing;
    uint32_t faults_clear_since_ms;
    bool faults_clear_timing;
    uint32_t ls_mismatch_since_ms[AERO_MAX_CHANNELS];
    bool ls_mismatch_timing[AERO_MAX_CHANNELS];

    aero_target_t last_target;
    uint32_t command_change_ms;

    uint32_t zone_eligible_since_ms;
    bool zone_eligible_timing;
} aero_supervisor_t;

/* ------------------------------------------------------------------ API */
void aero_config_init_tbd(aero_config_t *cfg);
bool aero_config_is_complete(const aero_config_t *cfg);

void aero_init(aero_supervisor_t *sup, const aero_config_t *cfg, uint32_t now_ms);
/* Replace thresholds on a running supervisor without resetting its state
 * (bench / simulation tuning). Refused (returns false, old config kept) if the
 * new config is incomplete or changes channel_count. */
bool aero_update_config(aero_supervisor_t *sup, const aero_config_t *cfg);
const aero_output_t *aero_tick(aero_supervisor_t *sup, const aero_inputs_t *in, uint32_t now_ms);

const char *aero_state_name(aero_state_t s);
const char *aero_reason_name(aero_reason_t r);
const char *aero_pos_status_name(aero_pos_status_t p);
const char *aero_ls_check_name(aero_ls_check_t c);
const char *aero_zone_status_name(aero_zone_status_t z);

/* Struct sizes, so host-side bindings can verify their layout matches. */
size_t aero_sizeof_config(void);
size_t aero_sizeof_inputs(void);
size_t aero_sizeof_output(void);
size_t aero_sizeof_supervisor(void);

#ifdef __cplusplus
}
#endif

#endif /* AERO_CORE_H */
