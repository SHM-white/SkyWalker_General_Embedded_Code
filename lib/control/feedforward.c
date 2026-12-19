#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>

#include <control/feedforward.h>

static bool feedforward_fields_are_finite(const control_feedforward_config *config) {
    return isfinite(config->k_bias) && isfinite(config->k_static) && isfinite(config->k_velocity) &&
           isfinite(config->k_acceleration) && isfinite(config->k_gravity) && isfinite(config->velocity_epsilon) &&
           isfinite(config->acceleration_epsilon) && isfinite(config->gravity_angle_offset_rad) &&
           isfinite(config->static_friction_ramp_rad_s);
}

static bool gravity_table_is_valid(const control_gravity_point *table, size_t count) {
    if (table == NULL || count == 0) {
        return false;
    }
    for (size_t i = 0; i < count; ++i) {
        if (!isfinite(table[i].angle_rad) || !isfinite(table[i].torque) ||
            (i > 0 && table[i].angle_rad <= table[i - 1].angle_rad)) {
            return false;
        }
    }
    return true;
}

static float gravity_table_torque(const control_gravity_point *table, size_t count, float angle) {
    if (angle <= table[0].angle_rad) {
        return table[0].torque;
    }
    for (size_t i = 1; i < count; ++i) {
        if (angle < table[i].angle_rad) {
            const control_gravity_point a = table[i - 1], b = table[i];
            const float t = (angle - a.angle_rad) / (b.angle_rad - a.angle_rad);
            return a.torque + t * (b.torque - a.torque);
        }
    }
    return table[count - 1].torque;
}

static float direction_from_reference(const control_feedforward_config *config,
                                      const control_feedforward_reference *reference) {
    if (config->static_friction_ramp_rad_s > 0.0f) {
        const float direction = reference->velocity_ref / config->static_friction_ramp_rad_s;
        return fminf(1.0f, fmaxf(-1.0f, direction));
    }

    if (fabsf(reference->velocity_ref) > config->velocity_epsilon) {
        return reference->velocity_ref > 0.0f ? 1.0f : -1.0f;
    }

    if (fabsf(reference->acceleration_ref) > config->acceleration_epsilon) {
        return reference->acceleration_ref > 0.0f ? 1.0f : -1.0f;
    }

    return 0.0f;
}

int control_feedforward_validate(const control_feedforward_config *config) {
    if (config == NULL) {
        return -EINVAL;
    }
    if (!feedforward_fields_are_finite(config)) {
        return -EINVAL;
    }
    if (config->velocity_epsilon < 0.0f || config->acceleration_epsilon < 0.0f ||
        config->static_friction_ramp_rad_s < 0.0f) {
        return -EINVAL;
    }
    switch (config->gravity_model) {
    case CONTROL_GRAVITY_NONE:
    case CONTROL_GRAVITY_SIN:
    case CONTROL_GRAVITY_COS:
        return 0;
    case CONTROL_GRAVITY_TABLE:
        return gravity_table_is_valid(config->gravity_table, config->gravity_table_count) ? 0 : -EINVAL;
    default:
        return -EINVAL;
    }
}

int control_feedforward_calculate(const control_feedforward_config *config,
                                  const control_feedforward_reference *reference, float *output) {
    if (reference == NULL || output == NULL) {
        return -EINVAL;
    }

    int ret = control_feedforward_validate(config);
    if (ret < 0) {
        return ret;
    }

    if (!isfinite(reference->position_ref_rad) || !isfinite(reference->velocity_ref) ||
        !isfinite(reference->acceleration_ref)) {
        return -EINVAL;
    }

    const float direction = direction_from_reference(config, reference);

    float gravity = 0.0f;
    switch (config->gravity_model) {
    case CONTROL_GRAVITY_NONE:
        gravity = 0.0f;
        break;
    case CONTROL_GRAVITY_SIN:
        gravity = config->k_gravity * sinf(reference->position_ref_rad - config->gravity_angle_offset_rad);
        break;
    case CONTROL_GRAVITY_COS:
        gravity = config->k_gravity * cosf(reference->position_ref_rad - config->gravity_angle_offset_rad);
        break;
    case CONTROL_GRAVITY_TABLE:
        gravity = gravity_table_torque(config->gravity_table, config->gravity_table_count, reference->position_ref_rad);
        break;
    default:
        return -EINVAL;
    }

    const float local_output = config->k_bias + config->k_static * direction +
                               config->k_velocity * reference->velocity_ref +
                               config->k_acceleration * reference->acceleration_ref + gravity;

    if (!isfinite(gravity) || !isfinite(local_output)) {
        return -ERANGE;
    }

    *output = local_output;
    return 0;
}
