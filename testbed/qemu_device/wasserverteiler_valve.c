/*
 * One Wasserverteiler valve, its rotor magnets, and its Hall sensor.
 * Two instances of this device are used by the Wasserverteiler module.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <math.h>

#include "qemu/bitops.h"
#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qobject/qdict.h"
#include "qobject/qjson.h"
#include "qobject/qobject.h"
#include "qobject/qstring.h"
#include "qom/object.h"
#include "qom/object_interfaces.h"
#include "qemu/timer.h"
#include "valve_model.h"

#define TYPE_GARTENNODE_WASSERVERTEILER_VALVE \
    "gartennode-wasserverteiler-valve"
OBJECT_DECLARE_SIMPLE_TYPE(WasserverteilerValve, GARTENNODE_WASSERVERTEILER_VALVE)

struct WasserverteilerValve {
    Object parent_obj;
    char *valve_id;
    char *node_configuration;
    char *error_configuration;
    char *open_relay_id;
    char *close_relay_id;
    char *hall_port;
    double magnet_positions[WG_VALVE_MAX_MAGNETS];
    unsigned int magnet_count;
    double travel_ms_per_90;
    double tolerance;
    int hall_pin;
    bool field_high;
    bool relay_open;
    bool relay_close;
    bool power_enabled;
    int open_relay_defect;
    int close_relay_defect;
    WgValveModel *model;
    QEMUTimer *timer;
};

static int64_t valve_now_us(void)
{
    return qemu_clock_get_us(QEMU_CLOCK_HOST);
}

static void valve_sync_model_config(WasserverteilerValve *s)
{
    WgValveConfig config = {
        .travel_time_ms_per_90 = s->travel_ms_per_90,
        .hall_tolerance_degrees = s->tolerance,
        .magnet_count = s->magnet_count,
        .hall_field_high = s->field_high,
    };
    memcpy(config.magnet_positions, s->magnet_positions,
           sizeof(config.magnet_positions));
    if (wg_valve_model_configure(s->model, &config) != 0) {
        error_report("Invalid configuration for Wasserverteiler valve %s",
                     s->valve_id);
        abort();
    }
    wg_valve_model_set_relay_errors(
        s->model, (WgRelayError)s->open_relay_defect,
        (WgRelayError)s->close_relay_defect);
}

static void valve_write_hall(WasserverteilerValve *s)
{
    g_autofree char *path = g_strdup_printf("/machine/soc/gpio%s",
                                            s->hall_port);
    Object *gpio = object_resolve_path(path, NULL);
    bool level = wg_valve_model_hall_level(s->model);

    if (gpio) {
        uint32_t inputs = object_property_get_uint(gpio, "input-state",
                                                    &error_abort);
        inputs = level ? inputs | BIT(s->hall_pin) : inputs & ~BIT(s->hall_pin);
        object_property_set_uint(gpio, "input-state", inputs, &error_abort);
    }
}

static void valve_update(WasserverteilerValve *s)
{
    valve_sync_model_config(s);
    wg_valve_model_update(s->model, s->relay_open, s->relay_close,
                          s->power_enabled, valve_now_us());
    valve_write_hall(s);
}

static void valve_timer_tick(void *opaque)
{
    WasserverteilerValve *s = opaque;

    valve_update(s);
    timer_mod(s->timer, qemu_clock_get_ms(QEMU_CLOCK_HOST) + 10);
}

static void valve_get_effective_relay(Object *obj, Visitor *v,
                                      const char *name, void *opaque,
                                      Error **errp)
{
    WasserverteilerValve *s = GARTENNODE_WASSERVERTEILER_VALVE(obj);
    bool is_open = (uintptr_t)opaque != 0;
    bool value;

    valve_update(s);
    value = wg_valve_model_effective_relay(s->model, is_open);
    visit_type_bool(v, name, &value, errp);
}

static void valve_get_number(Object *obj, Visitor *v, const char *name,
                             void *opaque, Error **errp)
{
    WasserverteilerValve *s = GARTENNODE_WASSERVERTEILER_VALVE(obj);
    double value;

    valve_update(s);
    value = wg_valve_model_angle(s->model);
    visit_type_number(v, name, &value, errp);
}

static void valve_set_angle(Object *obj, Visitor *v, const char *name,
                            void *opaque, Error **errp)
{
    WasserverteilerValve *s = GARTENNODE_WASSERVERTEILER_VALVE(obj);
    double value;

    if (!visit_type_number(v, name, &value, errp)) {
        return;
    }
    if (!isfinite(value)) {
        error_setg(errp, "valve angle must be finite");
        return;
    }
    valve_update(s);
    wg_valve_model_set_angle(s->model, value, valve_now_us());
    s->relay_open = false;
    s->relay_close = false;
    valve_update(s);
    valve_update(s);
}

static void valve_get_bool(Object *obj, Visitor *v, const char *name,
                           void *opaque, Error **errp)
{
    WasserverteilerValve *s = GARTENNODE_WASSERVERTEILER_VALVE(obj);
    bool *field = (bool *)((char *)s + (uintptr_t)opaque);
    bool value = *field;

    visit_type_bool(v, name, &value, errp);
}

static void valve_get_config_number(Object *obj, Visitor *v, const char *name,
                                    void *opaque, Error **errp)
{
    WasserverteilerValve *s = GARTENNODE_WASSERVERTEILER_VALVE(obj);
    double *field = (double *)((char *)s + (uintptr_t)opaque);
    double value = *field;

    visit_type_number(v, name, &value, errp);
}

static void valve_set_config_number(Object *obj, Visitor *v, const char *name,
                                    void *opaque, Error **errp)
{
    WasserverteilerValve *s = GARTENNODE_WASSERVERTEILER_VALVE(obj);
    double *field = (double *)((char *)s + (uintptr_t)opaque);
    uintptr_t offset = (uintptr_t)opaque;
    uintptr_t magnets_start = offsetof(WasserverteilerValve, magnet_positions);
    uintptr_t magnets_end = magnets_start + sizeof(s->magnet_positions);
    double value;

    if (!visit_type_number(v, name, &value, errp)) {
        return;
    }
    if (!isfinite(value) ||
        (field == &s->travel_ms_per_90 && (value < 1 || value > 300000)) ||
        (field == &s->tolerance && (value < 0 || value > 45)) ||
        (offset >= magnets_start && offset < magnets_end &&
         (value < 0 || value >= 360))) {
        error_setg(errp, "%s is outside its supported range", name);
        return;
    }
    *field = value;
    valve_update(s);
}

static void valve_get_magnet_count(Object *obj, Visitor *v, const char *name,
                                   void *opaque, Error **errp)
{
    WasserverteilerValve *s = GARTENNODE_WASSERVERTEILER_VALVE(obj);
    uint64_t value = s->magnet_count;

    visit_type_uint64(v, name, &value, errp);
}

static void valve_set_magnet_count(Object *obj, Visitor *v, const char *name,
                                   void *opaque, Error **errp)
{
    WasserverteilerValve *s = GARTENNODE_WASSERVERTEILER_VALVE(obj);
    uint64_t value;

    if (!visit_type_uint64(v, name, &value, errp)) {
        return;
    }
    if (value < 1 || value > 4) {
        error_setg(errp, "magnet count must be in 1..4");
        return;
    }
    s->magnet_count = value;
    valve_update(s);
}

static void valve_set_bool(Object *obj, Visitor *v, const char *name,
                           void *opaque, Error **errp)
{
    WasserverteilerValve *s = GARTENNODE_WASSERVERTEILER_VALVE(obj);
    bool *field = (bool *)((char *)s + (uintptr_t)opaque);
    bool value;

    if (!visit_type_bool(v, name, &value, errp)) {
        return;
    }
    valve_update(s);
    *field = value;
    valve_update(s);
}

static void valve_get_hall(Object *obj, Visitor *v, const char *name,
                           void *opaque, Error **errp)
{
    WasserverteilerValve *s = GARTENNODE_WASSERVERTEILER_VALVE(obj);
    uint32_t pin_value;
    g_autofree char *path = g_strdup_printf("/machine/soc/gpio%s", s->hall_port);
    Object *gpio = object_resolve_path(path, NULL);
    bool level = false;

    valve_update(s);
    if (gpio) {
        pin_value = object_property_get_uint(gpio, "input-state", errp);
        level = pin_value & BIT(s->hall_pin);
    }
    visit_type_bool(v, name, &level, errp);
}

static void valve_get_hall_pin(Object *obj, Visitor *v, const char *name,
                               void *opaque, Error **errp)
{
    WasserverteilerValve *s = GARTENNODE_WASSERVERTEILER_VALVE(obj);
    int64_t value = s->hall_pin;

    visit_type_int64(v, name, &value, errp);
}

static void valve_set_hall_pin(Object *obj, Visitor *v, const char *name,
                               void *opaque, Error **errp)
{
    WasserverteilerValve *s = GARTENNODE_WASSERVERTEILER_VALVE(obj);
    int64_t value;

    if (!visit_type_int64(v, name, &value, errp)) {
        return;
    }
    if (value < 0 || value > 15) {
        error_setg(errp, "hall pin must be in 0..15");
        return;
    }
    s->hall_pin = value;
    valve_write_hall(s);
}

static void valve_get_string(Object *obj, Visitor *v, const char *name,
                             void *opaque, Error **errp)
{
    WasserverteilerValve *s = GARTENNODE_WASSERVERTEILER_VALVE(obj);
    char **field = (char **)((char *)s + (uintptr_t)opaque);
    char *value = g_strdup(*field ?: "");

    visit_type_str(v, name, &value, errp);
    g_free(value);
}

static void valve_set_string(Object *obj, Visitor *v, const char *name,
                             void *opaque, Error **errp)
{
    WasserverteilerValve *s = GARTENNODE_WASSERVERTEILER_VALVE(obj);
    char **field = (char **)((char *)s + (uintptr_t)opaque);
    char *value;

    if (!visit_type_str(v, name, &value, errp)) {
        return;
    }
    g_free(*field);
    *field = g_strdup(value);
    g_free(value);
    valve_write_hall(s);
}

static int valve_relay_defect(QObject *value)
{
    const char *text;

    if (!value || qobject_type(value) == QTYPE_QNULL) {
        return 0;
    }
    if (qobject_type(value) != QTYPE_QSTRING) {
        return -1;
    }
    text = qstring_get_str(qobject_to(QString, value));
    if (!g_ascii_strcasecmp(text, "normal") ||
        !g_ascii_strcasecmp(text, "none")) {
        return 0;
    }
    if (!g_ascii_strcasecmp(text, "stays_open") ||
        !g_ascii_strcasecmp(text, "stay_open") ||
        !g_ascii_strcasecmp(text, "Stay OPEN") ||
        !g_ascii_strcasecmp(text, "stays-open") ||
        !g_ascii_strcasecmp(text, "stuck_open")) {
        return 1;
    }
    if (!g_ascii_strcasecmp(text, "stays_closed") ||
        !g_ascii_strcasecmp(text, "stay_closed") ||
        !g_ascii_strcasecmp(text, "Stay CLOSE") ||
        !g_ascii_strcasecmp(text, "stays-closed") ||
        !g_ascii_strcasecmp(text, "stuck_closed")) {
        return 2;
    }
    return -1;
}

static void valve_set_error_configuration(Object *obj, Visitor *v,
                                          const char *name, void *opaque,
                                          Error **errp)
{
    WasserverteilerValve *s = GARTENNODE_WASSERVERTEILER_VALVE(obj);
    g_autofree char *json = NULL;
    QObject *parsed;
    QDict *config;
    int open_defect, close_defect;

    if (!visit_type_str(v, name, &json, errp)) {
        return;
    }
    parsed = qobject_from_json(json, errp);
    if (!parsed) {
        return;
    }
    if (qobject_type(parsed) != QTYPE_QDICT) {
        error_setg(errp, "ERROR-configuration must be a JSON object");
        qobject_unref(parsed);
        return;
    }
    config = qobject_to(QDict, parsed);
    open_defect = valve_relay_defect(qdict_get(config, s->open_relay_id));
    close_defect = valve_relay_defect(qdict_get(config, s->close_relay_id));
    if (open_defect < 0 || close_defect < 0) {
        error_setg(errp, "relay defects must be none, stays_open, or stays_closed");
        qobject_unref(parsed);
        return;
    }
    s->open_relay_defect = open_defect;
    s->close_relay_defect = close_defect;
    g_free(s->error_configuration);
    s->error_configuration = g_strdup(json);
    qobject_unref(parsed);
    valve_update(s);
}

static void valve_init(Object *obj)
{
    WasserverteilerValve *s = GARTENNODE_WASSERVERTEILER_VALVE(obj);

    s->valve_id = g_strdup("");
    s->hall_port = g_strdup("a");
    s->node_configuration = g_strdup("{}");
    s->error_configuration = g_strdup("{}");
    s->open_relay_id = g_strdup("");
    s->close_relay_id = g_strdup("");
    s->magnet_positions[0] = 0.0;
    s->magnet_positions[1] = 180.0;
    s->magnet_count = 2;
    s->travel_ms_per_90 = 17000.0;
    s->tolerance = 10.0;
    s->hall_pin = 6;
    s->power_enabled = true;
    s->model = wg_valve_model_new(0.0, valve_now_us());
    g_assert(s->model != NULL);
    object_property_add(obj, "valve-id", "str", valve_get_string,
                        valve_set_string, NULL,
                        (void *)(uintptr_t)offsetof(WasserverteilerValve, valve_id));
    object_property_add(obj, "node-configuration", "str", valve_get_string,
                        valve_set_string, NULL,
                        (void *)(uintptr_t)offsetof(WasserverteilerValve,
                                                   node_configuration));
    object_property_add(obj, "error-configuration", "str", valve_get_string,
                        valve_set_error_configuration, NULL,
                        (void *)(uintptr_t)offsetof(WasserverteilerValve,
                                                   error_configuration));
    object_property_add(obj, "ERROR-configuration", "str", valve_get_string,
                        valve_set_error_configuration, NULL,
                        (void *)(uintptr_t)offsetof(WasserverteilerValve,
                                                   error_configuration));
    object_property_add(obj, "open-relay-id", "str", valve_get_string,
                        valve_set_string, NULL,
                        (void *)(uintptr_t)offsetof(WasserverteilerValve,
                                                   open_relay_id));
    object_property_add(obj, "close-relay-id", "str", valve_get_string,
                        valve_set_string, NULL,
                        (void *)(uintptr_t)offsetof(WasserverteilerValve,
                                                   close_relay_id));
    object_property_add(obj, "hall-port", "str", valve_get_string,
                        valve_set_string, NULL,
                        (void *)(uintptr_t)offsetof(WasserverteilerValve, hall_port));
    object_property_add(obj, "current-degree", "number", valve_get_number,
                        valve_set_angle, NULL, NULL);
    object_property_add(obj, "hall-level", "bool", valve_get_hall,
                        NULL, NULL, NULL);
#define NUMBER_PROPERTY(name, field) \
    object_property_add(obj, name, "number", valve_get_config_number, \
                        valve_set_config_number, NULL, \
                        (void *)(uintptr_t)offsetof(WasserverteilerValve, field))
    NUMBER_PROPERTY("travel-time-ms-per-90", travel_ms_per_90);
    NUMBER_PROPERTY("hall-tolerance-degrees", tolerance);
#undef NUMBER_PROPERTY
#define MAGNET_PROPERTY(index) \
    object_property_add(obj, "magnet-position-" #index, "number", \
                        valve_get_config_number, valve_set_config_number, NULL, \
                        (void *)(uintptr_t)(offsetof(WasserverteilerValve, \
                                                     magnet_positions) + \
                                            sizeof(double) * index))
    MAGNET_PROPERTY(0);
    MAGNET_PROPERTY(1);
    MAGNET_PROPERTY(2);
    MAGNET_PROPERTY(3);
#undef MAGNET_PROPERTY
    object_property_add(obj, "magnet-count", "uint64",
                        valve_get_magnet_count, valve_set_magnet_count,
                        NULL, NULL);
    object_property_add(obj, "hall-pin", "int64", valve_get_hall_pin,
                        valve_set_hall_pin, NULL, NULL);
#define BOOL_PROPERTY(name, field) \
    object_property_add(obj, name, "bool", valve_get_bool, valve_set_bool, \
                        NULL, (void *)(uintptr_t)offsetof(WasserverteilerValve, field))
    BOOL_PROPERTY("relay-open", relay_open);
    BOOL_PROPERTY("relay-close", relay_close);
    BOOL_PROPERTY("power-enabled", power_enabled);
    BOOL_PROPERTY("hall-field-high", field_high);
#undef BOOL_PROPERTY
    object_property_add(obj, "effective-relay-open", "bool",
                        valve_get_effective_relay, NULL, NULL, (void *)1);
    object_property_add(obj, "effective-relay-close", "bool",
                        valve_get_effective_relay, NULL, NULL, NULL);
}

static void valve_finalize(Object *obj)
{
    WasserverteilerValve *s = GARTENNODE_WASSERVERTEILER_VALVE(obj);

    timer_free(s->timer);
    wg_valve_model_free(s->model);
    g_free(s->valve_id);
    g_free(s->node_configuration);
    g_free(s->error_configuration);
    g_free(s->open_relay_id);
    g_free(s->close_relay_id);
    g_free(s->hall_port);
}

static void valve_complete(UserCreatable *uc, Error **errp)
{
    WasserverteilerValve *s = GARTENNODE_WASSERVERTEILER_VALVE(uc);

    valve_update(s);
    s->timer = timer_new_ms(QEMU_CLOCK_HOST, valve_timer_tick, s);
    timer_mod(s->timer, qemu_clock_get_ms(QEMU_CLOCK_HOST) + 10);
}

static void valve_class_init(ObjectClass *oc, const void *data)
{
    USER_CREATABLE_CLASS(oc)->complete = valve_complete;
}

static const TypeInfo wasserverteiler_valve_type = {
    .name = TYPE_GARTENNODE_WASSERVERTEILER_VALVE,
    .parent = TYPE_OBJECT,
    .instance_size = sizeof(WasserverteilerValve),
    .instance_init = valve_init,
    .instance_finalize = valve_finalize,
    .class_init = valve_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { TYPE_USER_CREATABLE },
        { }
    },
};

static void wasserverteiler_valve_register_types(void)
{
    type_register_static(&wasserverteiler_valve_type);
}
type_init(wasserverteiler_valve_register_types)
