/*
 * Minimal plain-C smoke test for the core. The full behavioral test suite
 * lives in tests/ (pytest, driving this same C code through ctypes).
 * Values here are SYNTHETIC test values, not vehicle thresholds.
 */
#include "aero_core.h"

#include <stdio.h>

static int failures = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);           \
            failures++;                                                      \
        }                                                                    \
    } while (0)

static void synthetic_config(aero_config_t *c)
{
    unsigned i;
    aero_config_init_tbd(c);
    for (i = 0; i < AERO_SIG_COUNT; i++) {
        c->signal_timeout_ms[i] = 50;
        c->signal_min[i] = -1000.0f;
        c->signal_max[i] = 1000.0f;
    }
    c->can_bus_timeout_ms = 100;
    c->inputs_stable_ms = 20;
    c->fault_recovery_stable_ms = 50;
    c->ld_entry_speed_mps = 20.0f;
    c->ld_exit_speed_mps = 18.0f;
    c->ld_entry_throttle = 0.9f;
    c->ld_exit_throttle = 0.8f;
    c->ld_entry_debounce_ms = 30;
    c->hdf_brake_bar = 2.0f;
    c->hdf_steering_rad = 0.1f;
    c->hdf_yaw_rate_rps = 0.2f;
    c->hdf_lat_accel_mps2 = 3.0f;
    c->channel_count = 3;
    for (i = 0; i < 3; i++) {
        c->hdf_position_deg[i] = 0.0f;
        c->ld_position_deg[i] = 30.0f;
    }
    c->position_tolerance_deg = 1.0f;
    c->motion_timeout_ms = 300;
    c->ls_expect_pressed_deg = 0.5f;
    c->ls_expect_released_deg = 3.0f;
    c->ls_debounce_ms = 20;
}

static void set_inputs(aero_inputs_t *in, uint32_t t, float speed, float throttle, float brake)
{
    const float v[AERO_SIG_COUNT] = {speed, throttle, brake, 0.0f, 0.0f, 0.0f};
    unsigned i;
    for (i = 0; i < AERO_SIG_COUNT; i++) {
        in->signal[i].value = v[i];
        in->signal[i].timestamp_ms = t;
        in->signal[i].received = true;
        in->signal[i].source_valid = true;
    }
    in->can_last_rx_ms = t;
    in->can_ever_rx = true;
}

int main(void)
{
    aero_config_t cfg;
    aero_supervisor_t sup;
    aero_inputs_t in = {0};
    const aero_output_t *out = NULL;
    uint32_t t;
    unsigned i;

    /* TBD config refuses to leave POWER_ON_INIT. */
    aero_config_init_tbd(&cfg);
    CHECK(!aero_config_is_complete(&cfg));
    synthetic_config(&cfg);
    cfg.ls_debounce_ms = AERO_TBD_MS; /* installed switches need their windows set */
    CHECK(!aero_config_is_complete(&cfg));
    aero_config_init_tbd(&cfg);
    aero_init(&sup, &cfg, 0);
    in.actuator_supply_good = true;
    out = aero_tick(&sup, &in, 5);
    CHECK(out->state == AERO_STATE_POWER_ON_INIT);
    CHECK(out->reason == AERO_REASON_CONFIG_INCOMPLETE);

    /* Synthetic config: boot -> wait -> HDF -> LD -> braking -> HDF. */
    synthetic_config(&cfg);
    CHECK(aero_config_is_complete(&cfg));
    aero_init(&sup, &cfg, 0);
    for (i = 0; i < AERO_MAX_CHANNELS; i++) {
        in.channel[i].output_sensor_ok = true;
        in.channel[i].comms_ok = true;
        in.channel[i].measured_output_deg = 0.0f;
        in.channel[i].limit_hdf_pressed = true; /* sitting at the HDF end */
    }
    for (t = 5; t <= 100; t += 5) {
        set_inputs(&in, t, 10.0f, 0.2f, 0.0f);
        out = aero_tick(&sup, &in, t);
    }
    CHECK(out->state == AERO_STATE_HIGH_DOWNFORCE);
    CHECK(out->output_confirmed);

    for (; t <= 200; t += 5) {
        set_inputs(&in, t, 30.0f, 1.0f, 0.0f);
        out = aero_tick(&sup, &in, t);
    }
    CHECK(out->state == AERO_STATE_REDUCED_DRAG);
    CHECK(out->target == AERO_TARGET_LD);

    set_inputs(&in, t, 30.0f, 1.0f, 10.0f);
    out = aero_tick(&sup, &in, t);
    CHECK(out->state == AERO_STATE_HIGH_DOWNFORCE);
    CHECK(out->reason == AERO_REASON_STABILITY_BRAKING);

    /* HDF switch reads released while the output sensor sits at HDF. */
    in.channel[AERO_CH_REAR_MAIN].limit_hdf_pressed = false;
    for (t += 5; t <= 260; t += 5) {
        set_inputs(&in, t, 30.0f, 1.0f, 10.0f);
        out = aero_tick(&sup, &in, t);
    }
    CHECK(out->channel_status[AERO_CH_REAR_MAIN] != AERO_POS_CONFIRMED);
    CHECK((out->latched_faults & AERO_FAULT_LIMIT_SWITCH) != 0u);
    CHECK(out->ls_fault_cause[AERO_CH_REAR_MAIN] == AERO_LS_NOT_PRESSED_AT_END);
    CHECK(out->state == AERO_STATE_COMMANDED_FALLBACK);

    /* Runtime threshold update keeps state; incomplete configs are refused. */
    {
        aero_config_t c2 = cfg;
        aero_state_t before = out->state;
        c2.ld_entry_speed_mps = 15.0f;
        c2.ld_exit_speed_mps = 12.0f;
        CHECK(aero_update_config(&sup, &c2));
        CHECK(sup.cfg.ld_entry_speed_mps == 15.0f && sup.out.state == before);
        c2.ld_exit_speed_mps = 16.0f; /* inverted hysteresis */
        CHECK(!aero_update_config(&sup, &c2));
        CHECK(sup.cfg.ld_exit_speed_mps == 12.0f);
    }

    /* DRS zones (kr27-01ZONE-dec): opens on corner exit only inside a zone; a zone ending does not close it;
     * braking closes it at once; no position -> reactive fallback. */
    synthetic_config(&cfg);
    cfg.zone_mode_enabled = true;
    CHECK(!aero_config_is_complete(&cfg)); /* zone values still TBD */
    cfg.zone_input_timeout_ms = 100;
    cfg.zone_entry_debounce_ms = 20;
    cfg.zone_entry_speed_mps = 12.0f;
    cfg.zone_exit_speed_mps = 9.0f;
    cfg.zone_entry_throttle = 0.6f;
    cfg.zone_exit_throttle = 0.4f;
    cfg.zone_entry_max_lat_accel_mps2 = 2.5f;
    cfg.zone_entry_max_steering_rad = 0.08f;
    cfg.zone_entry_max_yaw_rate_rps = 0.15f;
    CHECK(aero_config_is_complete(&cfg));
    cfg.zone_entry_max_lat_accel_mps2 = 4.0f; /* above hdf_lat_accel: would open into a close */
    CHECK(!aero_config_is_complete(&cfg));
    cfg.zone_entry_max_lat_accel_mps2 = 2.5f;
    aero_init(&sup, &cfg, 0);
    in.channel[AERO_CH_REAR_MAIN].limit_hdf_pressed = true;
    in.zone.received = true;
    in.zone.position_valid = true;
    in.zone.in_zone = false;
    for (t = 5; t <= 100; t += 5) {
        in.zone.timestamp_ms = t;
        set_inputs(&in, t, 30.0f, 1.0f, 0.0f); /* straight-line, but outside every zone */
        out = aero_tick(&sup, &in, t);
    }
    CHECK(out->state == AERO_STATE_HIGH_DOWNFORCE);
    CHECK(out->reason == AERO_REASON_HDF_OUTSIDE_ZONE);
    CHECK(out->zone_status == AERO_ZONE_ACTIVE);
    in.zone.in_zone = true;
    for (; t <= 200; t += 5) {
        in.zone.timestamp_ms = t;
        set_inputs(&in, t, 14.0f, 0.7f, 0.0f); /* corner exit: below the reactive 20 m/s gate */
        out = aero_tick(&sup, &in, t);
    }
    CHECK(out->state == AERO_STATE_REDUCED_DRAG);
    CHECK(out->reason == AERO_REASON_ZONE_ELIGIBLE);
    CHECK(out->ld_via_zone);
    in.zone.in_zone = false; /* zone ended: no pre-close */
    for (; t <= 260; t += 5) {
        in.zone.timestamp_ms = t;
        set_inputs(&in, t, 14.0f, 0.7f, 0.0f);
        out = aero_tick(&sup, &in, t);
    }
    CHECK(out->state == AERO_STATE_REDUCED_DRAG);
    in.zone.timestamp_ms = t;
    set_inputs(&in, t, 14.0f, 0.0f, 10.0f); /* brakes */
    out = aero_tick(&sup, &in, t);
    CHECK(out->state == AERO_STATE_HIGH_DOWNFORCE);
    CHECK(out->reason == AERO_REASON_STABILITY_BRAKING);
    CHECK(!out->ld_via_zone);
    in.zone.position_valid = false;
    in.zone.timestamp_ms = t + 5;
    set_inputs(&in, t + 5, 14.0f, 0.7f, 0.0f);
    out = aero_tick(&sup, &in, t + 5);
    CHECK(out->zone_status == AERO_ZONE_FALLBACK_NO_POSITION);

    printf("%s (%d failures)\n", failures ? "FAILED" : "OK", failures);
    return failures ? 1 : 0;
}
