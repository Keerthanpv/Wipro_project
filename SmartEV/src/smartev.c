#include "smartev.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

uint8_t frame_checksum(const CanFrame *frame) {
    uint8_t checksum = (uint8_t)((frame->id >> 8) ^ (frame->id & 0xffu) ^ frame->length);
    for (uint8_t i = 0; i < frame->length && i < 8; ++i) checksum ^= frame->data[i];
    return checksum;
}

bool frame_valid(const CanFrame *frame) {
    return frame != NULL && frame->length <= 8 && frame->checksum == frame_checksum(frame);
}

const char *state_name(VehicleState state) {
    switch (state) {
        case CRUISE: return "CRUISE";
        case SLOW: return "SLOW";
        case BRAKE: return "BRAKE";
        case STOPPED: return "STOPPED";
        default: return "UNKNOWN";
    }
}

void add_fault(Vehicle *vehicle, const char *code, uint32_t tick) {
    for (FaultNode *node = vehicle->faults; node != NULL; node = node->next) {
        if (strncmp(node->code, code, sizeof(node->code)) == 0) return;
    }
    FaultNode *node = (FaultNode *)calloc(1, sizeof(*node));
    if (node == NULL) return;
    strncpy(node->code, code, sizeof(node->code) - 1);
    node->first_seen = tick;
    node->next = vehicle->faults;
    vehicle->faults = node;
}

int clear_faults(Vehicle *vehicle, uint32_t tick) {
    (void)tick;
    int cleared = 0;
    FaultNode **cursor = &vehicle->faults;
    while (*cursor != NULL) {
        FaultNode *node = *cursor;
        if (vehicle->battery_c <= 60.0) {
            *cursor = node->next;
            free(node);
            ++cleared;
        } else {
            cursor = &node->next;
        }
    }
    return cleared;
}

void free_faults(Vehicle *vehicle) {
    FaultNode *node = vehicle->faults;
    while (node != NULL) {
        FaultNode *next = node->next;
        free(node);
        node = next;
    }
    vehicle->faults = NULL;
}

void write_obd(FILE *out, const Vehicle *vehicle, uint32_t tick) {
    fprintf(out, "OBD tick=%u 0x0D speed=%.1f km/h 0x05 coolant=%.1f C 0x5B charge=%.1f%% faults=",
            tick, vehicle->speed_kmh, vehicle->coolant_c, vehicle->charge_pct);
    if (vehicle->faults == NULL) {
        fputs("NONE", out);
    } else {
        for (const FaultNode *node = vehicle->faults; node != NULL; node = node->next) {
            fprintf(out, "%s%s", node == vehicle->faults ? "" : ",", node->code);
        }
    }
    fputc('\n', out);
}

void scenario_defaults(Scenario *scenario) {
    *scenario = (Scenario){
        .duration_seconds = SIM_SECONDS, .start_charge_percent = 80.0,
        .v2v_tick = 35, .v2v_duration_seconds = 5,
        .obstacle_start_tick = 20, .obstacle_clear_tick = 30,
        .lidar_m = 18.0, .camera_m = 19.0, .closing_speed_mps = 10.0,
        .road_row = 4, .road_col = 7, .goal_row = 7, .goal_col = 7,
        .coolant_hot_tick = 45, .coolant_cool_tick = 50,
        .battery_hot_tick = 55, .battery_cool_tick = 65,
        .coolant_hot_c = 95.0, .coolant_cool_c = 78.0,
        .battery_hot_c = 65.0, .battery_cool_c = 40.0,
        .dashboard_period = 5, .gps_period = 5,
        .low_battery_limit_percent = 20.0, .low_battery_speed_kmh = 30.0
    };
}

static void set_scenario_value(Scenario *s, const char *key, double value) {
    if (strcmp(key, "duration_seconds") == 0) s->duration_seconds = (uint32_t)value;
    else if (strcmp(key, "start_charge_percent") == 0) s->start_charge_percent = value;
    else if (strcmp(key, "v2v_tick") == 0) s->v2v_tick = (int)value;
    else if (strcmp(key, "v2v_duration_seconds") == 0) s->v2v_duration_seconds = (int)value;
    else if (strcmp(key, "obstacle_start_tick") == 0) s->obstacle_start_tick = (int)value;
    else if (strcmp(key, "obstacle_clear_tick") == 0) s->obstacle_clear_tick = (int)value;
    else if (strcmp(key, "obstacle_lidar_m") == 0) s->lidar_m = value;
    else if (strcmp(key, "obstacle_camera_m") == 0) s->camera_m = value;
    else if (strcmp(key, "obstacle_closing_speed_mps") == 0) s->closing_speed_mps = value;
    else if (strcmp(key, "road_row") == 0) s->road_row = (int)value;
    else if (strcmp(key, "road_col") == 0) s->road_col = (int)value;
    else if (strcmp(key, "goal_row") == 0) s->goal_row = (int)value;
    else if (strcmp(key, "goal_col") == 0) s->goal_col = (int)value;
    else if (strcmp(key, "coolant_hot_tick") == 0) s->coolant_hot_tick = (int)value;
    else if (strcmp(key, "coolant_cool_tick") == 0) s->coolant_cool_tick = (int)value;
    else if (strcmp(key, "battery_hot_tick") == 0) s->battery_hot_tick = (int)value;
    else if (strcmp(key, "battery_cool_tick") == 0) s->battery_cool_tick = (int)value;
    else if (strcmp(key, "coolant_hot_c") == 0) s->coolant_hot_c = value;
    else if (strcmp(key, "coolant_cool_c") == 0) s->coolant_cool_c = value;
    else if (strcmp(key, "battery_hot_c") == 0) s->battery_hot_c = value;
    else if (strcmp(key, "battery_cool_c") == 0) s->battery_cool_c = value;
    else if (strcmp(key, "dashboard_period") == 0) s->dashboard_period = (int)value;
    else if (strcmp(key, "gps_period") == 0) s->gps_period = (int)value;
    else if (strcmp(key, "low_battery_limit_percent") == 0) s->low_battery_limit_percent = value;
    else if (strcmp(key, "low_battery_speed_kmh") == 0) s->low_battery_speed_kmh = value;
}

int scenario_load(Scenario *scenario, const char *path, FILE *log) {
    FILE *input = fopen(path, "r");
    if (input == NULL) return -1;
    char line[256];
    unsigned int line_number = 0;
    while (fgets(line, sizeof(line), input) != NULL) {
        ++line_number;
        char key[80] = {0};
        double value = 0.0;
        if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') continue;
        if (sscanf(line, " %79[^=]=%lf", key, &value) == 2) {
            char *end = key + strlen(key) - 1;
            while (end >= key && (*end == ' ' || *end == '\t')) *end-- = '\0';
            set_scenario_value(scenario, key, value);
        } else if (log != NULL) {
            fprintf(log, "SCENARIO_WARNING line=%u reason=expected_key_value\n", line_number);
        }
    }
    fclose(input);
    return 0;
}

int scenario_validate(const Scenario *s, char *error, size_t error_size) {
    const char *message = NULL;
    if (s->duration_seconds == 0 || s->duration_seconds > 3600) message = "duration_seconds must be 1..3600";
    else if (s->start_charge_percent < 0.0 || s->start_charge_percent > 100.0) message = "start_charge_percent must be 0..100";
    else if (s->v2v_tick < 0 || s->v2v_tick >= (int)s->duration_seconds || s->v2v_duration_seconds <= 0 || s->v2v_tick + s->v2v_duration_seconds > (int)s->duration_seconds) message = "V2V timing is invalid";
    else if (s->obstacle_start_tick < 0 || s->obstacle_clear_tick <= s->obstacle_start_tick || s->obstacle_clear_tick > (int)s->duration_seconds) message = "obstacle timing is invalid";
    else if (s->lidar_m <= 0.0 || s->camera_m <= 0.0 || s->lidar_m > 650.0 || s->camera_m > 650.0) message = "sensor distance must be 0..650 m";
    else if (s->closing_speed_mps <= 0.0 || s->closing_speed_mps > 100.0) message = "closing speed is invalid";
    else if (s->road_row < 0 || s->road_row >= 8 || s->road_col < 0 || s->road_col >= 8 || s->goal_row < 0 || s->goal_row >= 8 || s->goal_col < 0 || s->goal_col >= 8) message = "road and goal coordinates must be on the 8x8 map";
    else if (s->coolant_hot_tick < 0 || s->coolant_cool_tick < s->coolant_hot_tick || s->coolant_cool_tick > (int)s->duration_seconds || s->battery_hot_tick < 0 || s->battery_cool_tick < s->battery_hot_tick || s->battery_cool_tick > (int)s->duration_seconds) message = "thermal timing is invalid";
    else if (s->coolant_hot_c < -40.0 || s->coolant_hot_c > 150.0 || s->coolant_cool_c < -40.0 || s->coolant_cool_c > 150.0 || s->coolant_hot_c < s->coolant_cool_c || s->battery_hot_c < -40.0 || s->battery_hot_c > 150.0 || s->battery_cool_c < -40.0 || s->battery_cool_c > 150.0 || s->battery_hot_c < s->battery_cool_c) message = "temperature must be -40..150 C with hot >= cool";
    else if (s->dashboard_period <= 0 || s->gps_period <= 0) message = "scheduler periods must be positive";
    else if (s->low_battery_limit_percent < 0.0 || s->low_battery_limit_percent > 100.0 || s->low_battery_speed_kmh <= 0.0 || s->low_battery_speed_kmh > 200.0) message = "low battery settings are invalid";
    if (message != NULL) {
        if (error != NULL && error_size > 0) snprintf(error, error_size, "%s", message);
        return -1;
    }
    return 0;
}
