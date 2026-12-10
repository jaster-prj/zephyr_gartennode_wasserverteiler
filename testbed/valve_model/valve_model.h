#ifndef GARTENNODE_VALVE_MODEL_H
#define GARTENNODE_VALVE_MODEL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WG_VALVE_MAX_MAGNETS 4

typedef enum {
    WG_RELAY_NORMAL = 0,
    WG_RELAY_STAY_OPEN = 1,
    WG_RELAY_STAY_CLOSE = 2,
} WgRelayError;

typedef struct {
    double travel_time_ms_per_90;
    double hall_tolerance_degrees;
    double magnet_positions[WG_VALVE_MAX_MAGNETS];
    size_t magnet_count;
    bool hall_field_high;
} WgValveConfig;

typedef struct WgValveModel WgValveModel;

WgValveModel *wg_valve_model_new(double initial_degree, uint64_t now_us);
void wg_valve_model_free(WgValveModel *model);

/* Configuration changes preserve the current mechanical angle. */
int wg_valve_model_configure(WgValveModel *model, const WgValveConfig *config);
void wg_valve_model_set_relay_errors(WgValveModel *model,
                                     WgRelayError open_error,
                                     WgRelayError close_error);
void wg_valve_model_set_angle(WgValveModel *model, double degree,
                              uint64_t now_us);

/*
 * Feed electrical relay inputs and supply state. OPEN and CLOSE select
 * different endpoints, but both rotate in positive degrees. If both relays
 * are actuated, the valve rotates continuously in the positive direction.
 */
void wg_valve_model_update(WgValveModel *model, bool relay_open,
                           bool relay_close, bool power_enabled,
                           uint64_t now_us);

double wg_valve_model_angle(const WgValveModel *model);
bool wg_valve_model_hall_level(const WgValveModel *model);
bool wg_valve_model_effective_relay(const WgValveModel *model,
                                    bool opening);
bool wg_relay_apply_error(bool relay_input, WgRelayError error);
double wg_valve_normalize_angle(double degree);

#ifdef __cplusplus
}
#endif

#endif
