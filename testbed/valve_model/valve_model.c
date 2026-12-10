#include "valve_model.h"

#include <math.h>
#include <stdlib.h>

typedef enum {
    VALVE_STATE_OPENING = 0,
    VALVE_STATE_CLOSING,
} ValveState;

struct WgValveModel {
    WgValveConfig config;
    double degree;
    uint64_t last_update_us;
    WgRelayError open_error;
    WgRelayError close_error;
    bool hall_level;
    bool power_enabled;
    bool effective_open;
    bool effective_close;
};

static ValveState wg_valve_model_state(double degree)
{
    if ((degree >= 0.0 && degree < 90.0) || 
        (degree >= 180.0 && degree < 270.0)) {
        return VALVE_STATE_OPENING;
    }
    return VALVE_STATE_CLOSING;
}

double wg_valve_normalize_angle(double degree)
{
    if (!isfinite(degree)) {
        return NAN;
    }
    degree = fmod(degree, 360.0);
    if (degree < 0.0) {
        degree += 360.0;
    }
    return degree >= 360.0 - 1e-6 ? 0.0 : degree;
}

static bool calculate_hall_level(const WgValveModel *model)
{
    size_t i;
    bool in_field = false;

    for (i = 0; i < model->config.magnet_count; i++) {
        double delta = fabs(model->degree - model->config.magnet_positions[i]);
        delta = fmin(delta, 360.0 - delta);
        if (delta <= model->config.hall_tolerance_degrees) {
            in_field = true;
            break;
        }
    }
    return in_field ? model->config.hall_field_high
                    : !model->config.hall_field_high;
}

bool wg_relay_apply_error(bool relay_input, WgRelayError error)
{
    switch (error) {
    case WG_RELAY_STAY_OPEN:
        return false;
    case WG_RELAY_STAY_CLOSE:
        return true;
    case WG_RELAY_NORMAL:
    default:
        return relay_input;
    }
}

WgValveModel *wg_valve_model_new(double initial_degree, uint64_t now_us)
{
    WgValveModel *model;

    if (!isfinite(initial_degree)) {
        return NULL;
    }
    model = calloc(1, sizeof(*model));
    if (model == NULL) {
        return NULL;
    }
    model->degree = wg_valve_normalize_angle(initial_degree);
    model->last_update_us = now_us;
    model->config.travel_time_ms_per_90 = 17000.0;
    model->config.hall_tolerance_degrees = 10.0;
    model->config.magnet_count = 2;
    model->config.magnet_positions[0] = 0.0;
    model->config.magnet_positions[1] = 180.0;
    model->hall_level = calculate_hall_level(model);
    return model;
}

void wg_valve_model_free(WgValveModel *model)
{
    free(model);
}

int wg_valve_model_configure(WgValveModel *model, const WgValveConfig *config)
{
    size_t i;

    if (model == NULL || config == NULL ||
        !isfinite(config->travel_time_ms_per_90) ||
        config->travel_time_ms_per_90 < 1.0 ||
        config->travel_time_ms_per_90 > 300000.0 ||
        !isfinite(config->hall_tolerance_degrees) ||
        config->hall_tolerance_degrees < 0.0 ||
        config->hall_tolerance_degrees > 45.0 ||
        config->magnet_count == 0 ||
        config->magnet_count > WG_VALVE_MAX_MAGNETS) {
        return -1;
    }
    for (i = 0; i < config->magnet_count; i++) {
        if (!isfinite(config->magnet_positions[i]) ||
            config->magnet_positions[i] < 0.0 ||
            config->magnet_positions[i] >= 360.0) {
            return -1;
        }
    }
    model->config = *config;
    return 0;
}

void wg_valve_model_set_relay_errors(WgValveModel *model,
                                     WgRelayError open_error,
                                     WgRelayError close_error)
{
    if (model == NULL) {
        return;
    }
    model->open_error = open_error;
    model->close_error = close_error;
}

void wg_valve_model_set_angle(WgValveModel *model, double degree,
                              uint64_t now_us)
{
    if (model == NULL || !isfinite(degree)) {
        return;
    }
    model->degree = wg_valve_normalize_angle(degree);
    model->hall_level = calculate_hall_level(model);
    model->effective_open = false;
    model->effective_close = false;
    model->power_enabled = false;
    model->last_update_us = now_us;
}

void wg_valve_model_update(WgValveModel *model, bool relay_open,
                           bool relay_close, bool power_enabled,
                           uint64_t now_us)
{
    uint64_t elapsed_us;
    double step;
    bool effective_open;
    bool effective_close;

    if (model == NULL) {
        return;
    }
    if (now_us < model->last_update_us) {
        now_us = model->last_update_us;
    }
    elapsed_us = now_us - model->last_update_us;
    model->last_update_us = now_us;

    effective_open = wg_relay_apply_error(relay_open,
                                                  model->open_error);
    effective_close = wg_relay_apply_error(relay_close,
                                                   model->close_error);

    if (model->power_enabled && elapsed_us > 0 &&
        (model->effective_open || model->effective_close)) {
        ValveState valve_state = wg_valve_model_state(model->degree);
        step = (double)elapsed_us * 90.0 / (model->config.travel_time_ms_per_90 * 1000.0);
        double next_degree = model->degree + step;
        if (valve_state == VALVE_STATE_OPENING && model->effective_open) {
            double endpoint = model->degree < 90.0 ? 90.0 : 270.0;

            if (model->effective_close) {
                model->degree = wg_valve_normalize_angle(next_degree);
            } else if (next_degree >= endpoint - 1e-6) {
                model->degree = endpoint;
            } else {
                model->degree = next_degree;
            }
        }
        else if (valve_state == VALVE_STATE_CLOSING && model->effective_close) {
            double endpoint = model->degree < 180.0 ? 180.0 : 360.0;

            if (model->effective_open) {
                model->degree = wg_valve_normalize_angle(next_degree);
            } else if (next_degree >= endpoint - 1e-6) {
                model->degree = endpoint >= 360.0 ? 0.0 : endpoint;
            } else {
                model->degree = next_degree;
            }
        }
    }

    model->hall_level = calculate_hall_level(model);

    if (model->power_enabled != power_enabled) {
        model->power_enabled = power_enabled;
    }
    if (model->effective_open != effective_open) {
        model->effective_open = effective_open;
    }
    if (model->effective_close != effective_close) {
        model->effective_close = effective_close;
    }


    // if (!power_enabled || (!model->effective_open && !model->effective_close)) {
    //     requested_command = VALVE_COMMAND_STOP;
    // } else if (model->effective_open && model->effective_close) {
    //     requested_command = VALVE_COMMAND_CONTINUOUS;
    // } else {
    //     requested_command = model->effective_open ? VALVE_COMMAND_OPEN
    //                                               : VALVE_COMMAND_CLOSE;
    // }

    // if (model->power_enabled &&
    //     model->active_command != VALVE_COMMAND_STOP &&
    //     (model->active_command == VALVE_COMMAND_CONTINUOUS ||
    //      model->target_valid) &&
    //     elapsed_us > 0) {
    //     /* Both OPEN and CLOSE commands rotate strictly in positive degrees. */
    //     step = (double)elapsed_us * 90.0 /
    //            (model->config.travel_time_ms_per_90 * 1000.0);
    //     if (model->active_command == VALVE_COMMAND_CONTINUOUS) {
    //         model->degree = wg_valve_normalize_angle(model->degree + step);
    //     } else {
    //         remaining = fmod(model->target_degree - model->degree + 360.0,
    //                          360.0);
    //         if (step >= remaining) {
    //             model->degree = wg_valve_normalize_angle(model->target_degree);
    //             model->target_valid = false;
    //         } else {
    //             model->degree = wg_valve_normalize_angle(model->degree + step);
    //         }
    //     }
    // }

    // if (requested_command != model->active_command) {
    //     model->active_command = requested_command;
    //     model->target_valid = false;
    //     if (requested_command == VALVE_COMMAND_OPEN ||
    //         requested_command == VALVE_COMMAND_CLOSE) {
    //         model->target_degree = next_endpoint_for_command(
    //             model->degree, requested_command);
    //         model->target_valid = model->target_degree >= 0.0;
    //     } else if (requested_command == VALVE_COMMAND_CONTINUOUS) {
    //         model->target_valid = false;
    //     }
    // }
    // model->power_enabled = power_enabled;
}

double wg_valve_model_angle(const WgValveModel *model)
{
    return model != NULL ? model->degree : 0.0;
}

bool wg_valve_model_hall_level(const WgValveModel *model)
{
    if (model == NULL) {
        return false;
    }
    return model->hall_level;
}

bool wg_valve_model_effective_relay(const WgValveModel *model,
                                    bool opening)
{
    if (model == NULL) {
        return false;
    }
    return opening ? model->effective_open : model->effective_close;
}
