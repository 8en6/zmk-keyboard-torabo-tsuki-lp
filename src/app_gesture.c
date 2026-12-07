#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/kernel.h>
#include <drivers/behavior.h>
#include <drivers/input_processor.h>
#include <dt-bindings/zmk/keys.h>
#include <zmk/behavior.h>
#include <zmk/endpoints.h>
#include <zmk/events/endpoint_changed.h>
#include <zmk/hid.h>

#include <app-gesture.h>

#define FLICK_DISTANCE 26
#define FLICK_IDLE_MS 55

K_MUTEX_DEFINE(gesture_lock);

static struct {
    uint8_t profile;
    uint8_t input_index;
    bool switching;
    bool fired;
    int x;
    int y;
    int64_t last_motion;
} gesture;

static void tap_key(uint32_t key, zmk_mod_flags_t modifiers) {
    if (zmk_hid_is_pressed(key) || zmk_hid_press(key) < 0) {
        return;
    }

    zmk_hid_register_mods(modifiers);
    zmk_endpoints_send_report(HID_USAGE_KEY);
    zmk_hid_release(key);
    zmk_hid_unregister_mods(modifiers);
    zmk_endpoints_send_report(HID_USAGE_KEY);
}

static void finish_gesture(void) {
    if (gesture.switching) {
        zmk_hid_unregister_mods(MOD_LALT);
        zmk_endpoints_send_report(HID_USAGE_KEY);
    }

    memset(&gesture, 0, sizeof(gesture));
}

static int gesture_pressed(struct zmk_behavior_binding *binding,
                           struct zmk_behavior_binding_event event) {
    if (binding->param1 != APP_GESTURE_WINDOWS && binding->param1 != APP_GESTURE_IPAD) {
        return -EINVAL;
    }

    k_mutex_lock(&gesture_lock, K_FOREVER);
    finish_gesture();
    gesture.profile = binding->param1;
    k_mutex_unlock(&gesture_lock);
    return ZMK_BEHAVIOR_OPAQUE;
}

static int gesture_released(struct zmk_behavior_binding *binding,
                            struct zmk_behavior_binding_event event) {
    k_mutex_lock(&gesture_lock, K_FOREVER);
    finish_gesture();
    k_mutex_unlock(&gesture_lock);
    return ZMK_BEHAVIOR_OPAQUE;
}

static int gesture_endpoint_changed(const zmk_event_t *event) {
    k_mutex_lock(&gesture_lock, K_FOREVER);
    finish_gesture();
    k_mutex_unlock(&gesture_lock);
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(app_gesture, gesture_endpoint_changed);
ZMK_SUBSCRIPTION(app_gesture, zmk_endpoint_changed);

#if IS_ENABLED(CONFIG_ZMK_BEHAVIOR_METADATA)
static const struct behavior_parameter_value_metadata gesture_profiles[] = {
    {.display_name = "Windows", .type = BEHAVIOR_PARAMETER_VALUE_TYPE_VALUE,
     .value = APP_GESTURE_WINDOWS},
    {.display_name = "iPadOS", .type = BEHAVIOR_PARAMETER_VALUE_TYPE_VALUE,
     .value = APP_GESTURE_IPAD},
};
static const struct behavior_parameter_metadata_set gesture_parameters = {
    .param1_values = gesture_profiles,
    .param1_values_len = ARRAY_SIZE(gesture_profiles),
};
static const struct behavior_parameter_metadata gesture_metadata = {
    .sets = &gesture_parameters,
    .sets_len = 1,
};
#endif

static const struct behavior_driver_api gesture_behavior_api = {
    .binding_pressed = gesture_pressed,
    .binding_released = gesture_released,
#if IS_ENABLED(CONFIG_ZMK_BEHAVIOR_METADATA)
    .parameter_metadata = &gesture_metadata,
#endif
};

BEHAVIOR_DT_DEFINE(DT_NODELABEL(app_gesture_hold), NULL, NULL, NULL, NULL, POST_KERNEL,
                   CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &gesture_behavior_api);

static void run_horizontal(bool left) {
    if (gesture.profile == APP_GESTURE_IPAD) {
        // iPadOS remaps Option to Globe in Hardware Keyboard > Modifier Keys.
        tap_key(left ? LEFT : RIGHT, MOD_LALT);
        return;
    }

    if (zmk_hid_is_pressed(TAB)) {
        return;
    }

    if (!gesture.switching) {
        zmk_hid_register_mods(MOD_LALT);
        gesture.switching = true;
    }
    tap_key(TAB, left ? MOD_LSFT : 0);
}

static void run_vertical(bool up) {
    if (gesture.profile == APP_GESTURE_IPAD) {
        tap_key(up ? UP : H, MOD_LALT);
    } else if (!gesture.switching) {
        if (up) {
            tap_key(TAB, MOD_LGUI);
        } else {
            tap_key(S, MOD_LGUI | MOD_LSFT);
        }
    }
}

static void accumulate_motion(const struct input_event *event, uint8_t index, bool invert_xy) {
    const int64_t now = k_uptime_get();

    if (gesture.input_index != index || now - gesture.last_motion >= FLICK_IDLE_MS) {
        gesture.x = 0;
        gesture.y = 0;
        gesture.fired = false;
        gesture.input_index = index;
    }

    gesture.last_motion = now;
    if (gesture.fired) {
        return;
    }

    int delta = CLAMP(event->value, -2 * FLICK_DISTANCE, 2 * FLICK_DISTANCE);
    int *axis = event->code == INPUT_REL_X ? &gesture.x : &gesture.y;
    *axis = CLAMP(*axis + (invert_xy ? -delta : delta), -2 * FLICK_DISTANCE, 2 * FLICK_DISTANCE);
}

static void finish_sample(void) {
    if (gesture.fired) {
        return;
    }

    int x = abs(gesture.x);
    int y = abs(gesture.y);
    if (x >= FLICK_DISTANCE && x > y) {
        run_horizontal(gesture.x < 0);
    } else if (y >= FLICK_DISTANCE && y > x) {
        run_vertical(gesture.y < 0);
    } else {
        return;
    }

    gesture.fired = true;
}

static int process_gesture(const struct device *dev, struct input_event *event, uint32_t invert_xy,
                           uint32_t unused, struct zmk_input_processor_state *state) {
    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    k_mutex_lock(&gesture_lock, K_FOREVER);
    if (!gesture.profile) {
        k_mutex_unlock(&gesture_lock);
        return ZMK_INPUT_PROC_CONTINUE;
    }

    bool is_xy = event->code == INPUT_REL_X || event->code == INPUT_REL_Y;
    if (is_xy && event->value != 0) {
        accumulate_motion(event, state->input_device_index, invert_xy);
    }
    if (event->sync && state->input_device_index == gesture.input_index) {
        finish_sample();
    }

    // Layer overrides in ZMK v0.3 can forward STOP to the listener as CONTINUE.
    // Clear the delta as well so this never leaks cursor movement or scrolling.
    event->value = 0;
    k_mutex_unlock(&gesture_lock);
    return ZMK_INPUT_PROC_STOP;
}

static const struct zmk_input_processor_driver_api gesture_processor_api = {
    .handle_event = process_gesture,
};

DEVICE_DT_DEFINE(DT_NODELABEL(app_gesture), NULL, NULL, NULL, NULL, POST_KERNEL,
                 CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &gesture_processor_api);
