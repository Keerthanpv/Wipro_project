#ifndef SMARTEV_H
#define SMARTEV_H

#include <stdint.h>
#include <stdio.h>
#include <stdbool.h>

#define SIM_SECONDS 70
#define MAX_FAULTS 16
#define MAX_PATH 128
#define V2V_PORT 39001
#define CONTROL_PORT 39002

typedef struct {
    uint32_t duration_seconds;
    double start_charge_percent;
    int v2v_tick;
    int v2v_duration_seconds;
    int obstacle_start_tick;
    int obstacle_clear_tick;
    double lidar_m;
    double camera_m;
    double closing_speed_mps;
    int road_row;
    int road_col;
    int goal_row;
    int goal_col;
    int coolant_hot_tick;
    int coolant_cool_tick;
    int battery_hot_tick;
    int battery_cool_tick;
    double coolant_hot_c;
    double coolant_cool_c;
    double battery_hot_c;
    double battery_cool_c;
    int dashboard_period;
    int gps_period;
    double low_battery_limit_percent;
    double low_battery_speed_kmh;
} Scenario;

typedef enum { CRUISE, SLOW, BRAKE, STOPPED } VehicleState;

enum WarningFlags {
    WARN_NONE = 0,
    WARN_HIGH_SPEED = 1u << 0,
    WARN_LOW_BATTERY = 1u << 1,
    WARN_OBSTACLE = 1u << 2,
    WARN_V2V = 1u << 3,
    WARN_OVERHEAT = 1u << 4,
    WARN_ATTACK = 1u << 5
};

typedef struct {
    uint16_t id;
    uint8_t length;
    uint8_t data[8];
    uint8_t checksum;
} CanFrame;

typedef struct FaultNode {
    char code[7];
    uint32_t first_seen;
    struct FaultNode *next;
} FaultNode;

typedef struct {
    double speed_kmh;
    double requested_kmh;
    double pwm;
    double charge_pct;
    double coolant_c;
    double battery_c;
    double lidar_m;
    double camera_m;
    int row;
    int col;
    int goal_row;
    int goal_col;
    bool media_on;
    bool fan_on;
    bool clear_request;
    VehicleState state;
    uint32_t warnings;
    FaultNode *faults;
    double integral;
    double previous_error;
    double driver_request_kmh;
    uint32_t v2v_until_tick;
    uint16_t path[MAX_PATH];
    size_t path_len;
    size_t path_index;
    bool blocked[8][8];
    bool manual_brake;
    bool manual_stop;
    bool paused;
    /* Manual sensor commands persist until the live session is reset. */
    bool manual_coolant_override;
    bool manual_battery_override;
    bool manual_charge_override;
} Vehicle;

uint8_t frame_checksum(const CanFrame *frame);
bool frame_valid(const CanFrame *frame);
const char *state_name(VehicleState state);
void add_fault(Vehicle *vehicle, const char *code, uint32_t tick);
int clear_faults(Vehicle *vehicle, uint32_t tick);
void free_faults(Vehicle *vehicle);
void write_obd(FILE *out, const Vehicle *vehicle, uint32_t tick);
void scenario_defaults(Scenario *scenario);
int scenario_load(Scenario *scenario, const char *path, FILE *log);
int scenario_validate(const Scenario *scenario, char *error, size_t error_size);

#endif
