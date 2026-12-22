#define _DEFAULT_SOURCE
#include "smartev.h"
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <netinet/in.h>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

typedef void (*FrameHandler)(Vehicle *, const CanFrame *, uint32_t, FILE *);
typedef void (*TaskCallback)(Vehicle *, uint32_t, FILE *, FILE *, const Scenario *);
typedef struct {
    const char *name;
    uint32_t period;
    uint32_t next_tick;
    TaskCallback callback;
} SchedulerTask;

static volatile sig_atomic_t running = 1;
static bool live_dashboard = false;
static bool realtime_mode = false;

static void stop_requested(int signal_number) { (void)signal_number; running = 0; }

static void send_frame(int fd, uint16_t id, uint8_t length, const uint8_t *data, bool corrupt) {
    CanFrame frame = {0};
    frame.id = id; frame.length = length;
    if (data != NULL && length <= 8) memcpy(frame.data, data, length);
    frame.checksum = frame_checksum(&frame);
    if (corrupt) frame.checksum ^= 0xffu;
    ssize_t written = write(fd, &frame, sizeof(frame));
    if (written != (ssize_t)sizeof(frame)) _exit(EXIT_FAILURE);
}

static void sensor_process(int fd, const Scenario *scenario) {
    int udp = socket(AF_INET, SOCK_DGRAM, 0);
    if (udp < 0) _exit(EXIT_FAILURE);
    struct sockaddr_in destination = {0};
    destination.sin_family = AF_INET;
    destination.sin_port = htons(V2V_PORT);
    if (inet_pton(AF_INET, "127.0.0.1", &destination.sin_addr) != 1) _exit(EXIT_FAILURE);
    for (uint32_t tick = 0; tick < scenario->duration_seconds && running; ++tick) {
        uint8_t temperature[2] = {25, 25};
        uint16_t lidar_cm = (uint16_t)lround(scenario->lidar_m * 100.0);
        uint16_t camera_cm = (uint16_t)lround(scenario->camera_m * 100.0);
        uint8_t obstacle[4] = {(uint8_t)(lidar_cm >> 8), (uint8_t)lidar_cm,
                               (uint8_t)(camera_cm >> 8), (uint8_t)camera_cm};
        if (tick >= (uint32_t)scenario->coolant_hot_tick && tick < (uint32_t)scenario->coolant_cool_tick) temperature[0] = (uint8_t)lround(scenario->coolant_hot_c);
        if (tick >= (uint32_t)scenario->coolant_cool_tick) temperature[0] = (uint8_t)lround(scenario->coolant_cool_c);
        if (tick >= (uint32_t)scenario->battery_hot_tick && tick < (uint32_t)scenario->battery_cool_tick) temperature[1] = (uint8_t)lround(scenario->battery_hot_c);
        if (tick >= (uint32_t)scenario->battery_cool_tick) temperature[1] = (uint8_t)lround(scenario->battery_cool_c);
        if (tick == 0 || tick == 10) {
            uint8_t speed[2] = {(uint8_t)(tick == 10 ? 90 : 40), 0};
            send_frame(fd, 0x120, 2, speed, false);
        }
        if (tick == 0) {
            uint8_t battery[2] = {(uint8_t)lround(scenario->start_charge_percent), 0};
            send_frame(fd, 0x130, 2, battery, false);
        }
        send_frame(fd, 0x140, 2, temperature, false);
        if (tick >= (uint32_t)scenario->obstacle_start_tick && tick < (uint32_t)scenario->obstacle_clear_tick) send_frame(fd, 0x150, 4, obstacle, false);
        if (tick == 25) { uint8_t road[2] = {(uint8_t)scenario->road_row, (uint8_t)scenario->road_col}; send_frame(fd, 0x160, 2, road, false); }
        if (tick == 15) { uint8_t bad_id[1] = {0}; send_frame(fd, 0x666, 1, bad_id, false); send_frame(fd, 0x120, 9, bad_id, false); }
        if (tick == 16) { uint8_t value[2] = {90, 0}; for (int i = 0; i < 8; ++i) send_frame(fd, 0x120, 2, value, false); }
        if (tick == 17) { uint8_t value[2] = {90, 0}; send_frame(fd, 0x120, 2, value, true); }
        if (tick == (uint32_t)scenario->v2v_tick && udp >= 0) {
            const char *message = "BRAKE";
            if (sendto(udp, message, strlen(message), 0, (struct sockaddr *)&destination, sizeof(destination)) != (ssize_t)strlen(message)) _exit(EXIT_FAILURE);
        }
        uint8_t tick_data[1] = {(uint8_t)tick}; send_frame(fd, 0x1ff, 1, tick_data, false);
        usleep(10000);
    }
    if (udp >= 0) close(udp);
    close(fd);
    _exit(EXIT_SUCCESS);
}

static void handle_speed(Vehicle *v, const CanFrame *f, uint32_t tick, FILE *log) {
    (void)tick; (void)log; v->driver_request_kmh = (double)f->data[0]; v->requested_kmh = v->driver_request_kmh;
}
static void handle_battery(Vehicle *v, const CanFrame *f, uint32_t tick, FILE *log) {
    (void)tick; (void)log; if (!v->manual_charge_override && f->data[0] <= 100) v->charge_pct = (double)f->data[0];
}
static void handle_temperature(Vehicle *v, const CanFrame *f, uint32_t tick, FILE *log) {
    (void)tick; (void)log;
    if (!v->manual_coolant_override) v->coolant_c = f->data[0];
    if (!v->manual_battery_override) v->battery_c = f->data[1];
}
static void handle_obstacle(Vehicle *v, const CanFrame *f, uint32_t tick, FILE *log) {
    (void)tick; (void)log;
    v->lidar_m = (double)(((uint16_t)f->data[0] << 8) | f->data[1]) / 100.0;
    v->camera_m = (double)(((uint16_t)f->data[2] << 8) | f->data[3]) / 100.0;
}
static void handle_road(Vehicle *v, const CanFrame *f, uint32_t tick, FILE *log) {
    if (f->data[0] < 8 && f->data[1] < 8) {
        fprintf(log, "CAN_ACCEPT tick=%u id=0x160 row=%u col=%u checksum=valid\n", tick, f->data[0], f->data[1]);
        v->blocked[f->data[0]][f->data[1]] = true;
        fprintf(log, "ROUTE_UPDATE tick=%u blocked_cell=(%u,%u) current=(%d,%d) reroute=A*\n", tick, f->data[0], f->data[1], v->row, v->col);
    }
}

static bool known_id(uint16_t id) { return id == 0x120 || id == 0x130 || id == 0x140 || id == 0x150 || id == 0x160 || id == 0x1ff; }

static int expected_length(uint16_t id) {
    switch (id) {
        case 0x120: case 0x130: case 0x140: case 0x160: return 2;
        case 0x150: return 4;
        case 0x1ff: return 1;
        default: return -1;
    }
}

static double fused_distance(const Vehicle *v) {
    const double w_lidar = 1.0 / 0.04, w_camera = 1.0 / 0.16;
    return (v->lidar_m * w_lidar + v->camera_m * w_camera) / (w_lidar + w_camera);
}

static void initialize_route_map(Vehicle *v) {
    static const char map[8][9] = {
        "........", ".####...", "....#...", "..#.#.#.", "..#...#.", "..####..", "......#.", "...#...."
    };
    for (int row = 0; row < 8; ++row) {
        for (int col = 0; col < 8; ++col) v->blocked[row][col] = map[row][col] == '#';
    }
}

static void route_visualize(const Vehicle *v, FILE *log, uint32_t tick) {
    fprintf(log, "ROUTE_VISUAL tick=%u\n", tick);
    for (int row = 0; row < 8; ++row) {
        fputs("ROUTE_ROW ", log);
        for (int col = 0; col < 8; ++col) {
            bool on_path = false;
            for (size_t i = 0; i < v->path_len; ++i) {
                if (v->path[i] == (uint16_t)(row * 8 + col)) { on_path = true; break; }
            }
            fputc(v->blocked[row][col] ? '#' : (on_path ? '*' : '.'), log);
        }
        fputc('\n', log);
    }
}

static void pid_step(Vehicle *v, double target) {
    const double error = target - v->speed_kmh;
    v->integral = fmax(-100.0, fmin(100.0, v->integral + error));
    const double derivative = error - v->previous_error;
    v->pwm = fmax(0.0, fmin(100.0, 3.0 * error + 0.08 * v->integral + 0.2 * derivative));
    v->previous_error = error;
    v->speed_kmh += (v->pwm / 100.0) * 18.0 - 3.0;
    if (v->speed_kmh < 0.0) v->speed_kmh = 0.0;
}

static void route_plan(Vehicle *v, FILE *log, uint32_t tick) {
    int start = v->row * 8 + v->col;
    const int goal = v->goal_row * 8 + v->goal_col;
    int g[64], parent[64], open[64] = {0}, closed[64] = {0};
    for (int i = 0; i < 64; ++i) { g[i] = 1000000; parent[i] = -1; }
    if (v->blocked[v->row][v->col] || v->blocked[v->goal_row][v->goal_col]) {
        v->path_len = 0;
        fprintf(log, "A_STAR_FAILURE tick=%u reason=blocked_start_or_goal start=(%d,%d) goal=(%d,%d)\n", tick, v->row, v->col, v->goal_row, v->goal_col);
        route_visualize(v, log, tick);
        return;
    }
    g[start] = 0; open[start] = 1;
    while (open[goal] == 0) {
        int current = -1, best = 1000000, best_h = 1000000;
        for (int i = 0; i < 64; ++i) {
            if (open[i] && !closed[i]) {
                int row = i / 8, col = i % 8;
                int h = abs(v->goal_row - row) + abs(v->goal_col - col);
                /* Prefer the node closest to the destination on equal f scores.
                 * This keeps a replan from walking back over already travelled
                 * cells when several shortest paths are available. */
                if (g[i] + h < best || (g[i] + h == best && h < best_h)) {
                    best = g[i] + h;
                    best_h = h;
                    current = i;
                }
            }
        }
        if (current < 0) break;
        open[current] = 0; closed[current] = 1;
        int row = current / 8, col = current % 8;
        const int dr[4] = {-1, 1, 0, 0}, dc[4] = {0, 0, -1, 1};
        for (int n = 0; n < 4; ++n) {
            int nr = row + dr[n], nc = col + dc[n];
            if (nr < 0 || nr >= 8 || nc < 0 || nc >= 8 || v->blocked[nr][nc]) continue;
            int next = nr * 8 + nc, tentative = g[current] + 1;
            if (tentative < g[next]) { g[next] = tentative; parent[next] = current; open[next] = 1; }
        }
    }
    if (!closed[goal] && !open[goal]) {
        v->path_len = 0;
        fprintf(log, "A_STAR_FAILURE tick=%u reason=unreachable start=(%d,%d) goal=(%d,%d)\n", tick, v->row, v->col, v->goal_row, v->goal_col);
        route_visualize(v, log, tick);
        return;
    }
    int reverse_path[MAX_PATH], count = 0;
    for (int cell = goal; cell >= 0 && count < MAX_PATH; cell = parent[cell]) {
        reverse_path[count++] = cell;
        if (cell == start) break;
    }
    v->path_len = 0;
    while (count > 0) v->path[v->path_len++] = (uint16_t)reverse_path[--count];
    v->path_index = 0;
    fprintf(log, "A_STAR tick=%u planned_nodes=%zu start=(%d,%d) goal=(%d,%d)\n", tick, v->path_len, v->row, v->col, v->goal_row, v->goal_col);
    route_visualize(v, log, tick);
}

static void task_route_gps(Vehicle *v, uint32_t tick, FILE *log, FILE *gps, const Scenario *scenario) {
    (void)log;
    /* Tick zero records the physical start position before any movement. */
    if (tick != 0 && v->speed_kmh > 0.0 && v->state != STOPPED && v->path_index + 1 < v->path_len) {
        ++v->path_index;
        v->row = (int)(v->path[v->path_index] / 8);
        v->col = (int)(v->path[v->path_index] % 8);
    }
    fprintf(gps, "%u,%d,%d,%.4f,%.4f\n", tick, v->row, v->col, 12.9340 + 0.0005 * v->row, 77.5340 + 0.0005 * v->col);
    (void)scenario;
}

static const char *warning_names(uint32_t flags) {
    static char names[160];
    names[0] = '\0';
    if (flags == WARN_NONE) return "NONE";
    const struct { uint32_t bit; const char *name; } entries[] = {
        {WARN_HIGH_SPEED, "HIGH_SPEED"}, {WARN_LOW_BATTERY, "LOW_BATTERY"},
        {WARN_OBSTACLE, "OBSTACLE"}, {WARN_V2V, "V2V_BRAKE"},
        {WARN_OVERHEAT, "OVERHEAT"}, {WARN_ATTACK, "NETWORK_ATTACK"}
    };
    size_t used = 0;
    for (size_t i = 0; i < sizeof(entries) / sizeof(entries[0]); ++i) {
        if ((flags & entries[i].bit) != 0 && used < sizeof(names) - 1) {
            int written = snprintf(names + used, sizeof(names) - used, "%s%s", used == 0 ? "" : ",", entries[i].name);
            if (written > 0) used += (size_t)written;
        }
    }
    return names;
}

static void dashboard(uint32_t tick, const Vehicle *v, FILE *log) {
    const char *names = warning_names(v->warnings);
    fprintf(log, "DASHBOARD t=%02u speed=%5.1f driver=%5.1f target=%5.1f pwm=%5.1f charge=%5.1f%% state=%-7s media=%s fan=%s warnings=0x%02x (%s) cell=(%d,%d)\n",
            tick, v->speed_kmh, v->driver_request_kmh, v->requested_kmh, v->pwm, v->charge_pct, state_name(v->state),
            v->media_on ? "ON" : "MUTED", v->fan_on ? "ON" : "OFF", v->warnings, names, v->row, v->col);
    int next_row = v->row;
    int next_col = v->col;
    if (v->path_index + 1 < v->path_len) {
        const uint16_t next = v->path[v->path_index + 1];
        next_row = next / 8;
        next_col = next % 8;
    }
    const int distance = abs(v->goal_row - v->row) + abs(v->goal_col - v->col);
    const char *direction = next_row < v->row ? "UP" : next_row > v->row ? "DOWN" :
                            next_col < v->col ? "LEFT" : next_col > v->col ? "RIGHT" : "ARRIVED";
    fprintf(log, "ROUTE_PROGRESS t=%02u current=(%d,%d) next=(%d,%d) step=%zu/%zu distance=%d direction=%s\n",
            tick, v->row, v->col, next_row, next_col, v->path_index, v->path_len > 0 ? v->path_len - 1 : 0,
            distance, direction);
    if (live_dashboard) {
        printf("\033[2J\033[H");
        printf("SmartEV LIVE DASHBOARD\n");
        printf("tick=%02u speed=%5.1f driver=%5.1f target=%5.1f pwm=%5.1f charge=%5.1f%% state=%s media=%s fan=%s warnings=0x%02x (%s) cell=(%d,%d)\n",
               tick, v->speed_kmh, v->driver_request_kmh, v->requested_kmh, v->pwm, v->charge_pct, state_name(v->state),
               v->media_on ? "ON" : "MUTED", v->fan_on ? "ON" : "OFF", v->warnings, names, v->row, v->col);
        fflush(stdout);
    } else {
        printf("DASHBOARD t=%02u speed=%5.1f pwm=%5.1f charge=%5.1f%% state=%s warnings=%s cell=(%d,%d)\n",
               tick, v->speed_kmh, v->pwm, v->charge_pct, state_name(v->state), names, v->row, v->col);
    }
}

static void task_dashboard(Vehicle *v, uint32_t tick, FILE *log, FILE *gps, const Scenario *scenario) {
    (void)gps; (void)scenario; dashboard(tick, v, log);
}

static void task_obd(Vehicle *v, uint32_t tick, FILE *log, FILE *gps, const Scenario *scenario) {
    (void)gps; (void)scenario;
    if (tick == 60) write_obd(log, v, tick);
}

static void run_scheduler(SchedulerTask *tasks, size_t task_count, Vehicle *v, uint32_t tick,
                          FILE *log, FILE *gps, const Scenario *scenario) {
    for (size_t i = 0; i < task_count; ++i) {
        if (tick >= tasks[i].next_tick) {
            tasks[i].callback(v, tick, log, gps, scenario);
            tasks[i].next_tick += tasks[i].period;
            fprintf(log, "SCHEDULER task=%s tick=%u\n", tasks[i].name, tick);
        }
    }
}

static void reset_pid(Vehicle *v) {
    v->integral = 0.0;
    v->previous_error = 0.0;
    v->pwm = 0.0;
}

static void write_telemetry(FILE *out, uint32_t tick, const Vehicle *v, const char *status);

static bool parse_value_command(const char *message, const char *name, double *value) {
    char trailing = '\0';
    char format[32];
    snprintf(format, sizeof(format), "%s %%lf %%c", name);
    return sscanf(message, format, value, &trailing) == 1;
}

static void receive_control_commands(int fd, Vehicle *v, uint32_t tick, FILE *log,
                                     bool *paused, bool *step_once, FILE *telemetry) {
    if (fd < 0) return;
    for (;;) {
        char message[64] = {0};
        ssize_t received = recvfrom(fd, message, sizeof(message) - 1, MSG_DONTWAIT, NULL, NULL);
        if (received < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) return;
            return;
        }
        message[received] = '\0';
        double value = 0.0;
        bool changed_input = false;
        if (parse_value_command(message, "SPEED", &value) && value >= 0.0 && value <= 130.0) {
            v->driver_request_kmh = value;
            v->requested_kmh = value;
            changed_input = true;
            fprintf(log, "CONTROL_ACCEPT tick=%u command=SPEED driver_request=%.1f target=%.1f\n", tick, v->driver_request_kmh, v->requested_kmh);
        } else if (parse_value_command(message, "COOLANT", &value) && value >= -40.0 && value <= 150.0) {
            v->coolant_c = value;
            v->manual_coolant_override = true;
            v->fan_on = value >= 90.0 ? true : (value <= 80.0 ? false : v->fan_on);
            changed_input = true;
            fprintf(log, "CONTROL_ACCEPT tick=%u command=COOLANT value=%.1f override=persistent\n", tick, value);
        } else if (parse_value_command(message, "BATTERY_TEMP", &value) && value >= -40.0 && value <= 150.0) {
            v->battery_c = value;
            v->manual_battery_override = true;
            changed_input = true;
            if (value > 60.0) {
                add_fault(v, "P0A7E", tick);
                v->warnings |= WARN_OVERHEAT;
                v->state = STOPPED;
                v->speed_kmh = 0.0;
                reset_pid(v);
                fprintf(log, "FAULT_STORE tick=%u code=P0A7E source=manual_command\n", tick);
            }
            fprintf(log, "CONTROL_ACCEPT tick=%u command=BATTERY_TEMP value=%.1f override=persistent\n", tick, value);
        } else if (parse_value_command(message, "CHARGE", &value) && value >= 0.0 && value <= 100.0) {
            v->charge_pct = value;
            v->manual_charge_override = true;
            changed_input = true;
            fprintf(log, "CONTROL_ACCEPT tick=%u command=CHARGE value=%.1f override=persistent\n", tick, value);
        } else if (strncmp(message, "COOLANT", 7) == 0 || strncmp(message, "BATTERY_TEMP", 12) == 0 || strncmp(message, "CHARGE", 6) == 0) {
            fprintf(log, "CONTROL_REJECT tick=%u command=%s reason=value_out_of_range_or_malformed\n", tick,
                    strncmp(message, "COOLANT", 7) == 0 ? "COOLANT" : (strncmp(message, "BATTERY_TEMP", 12) == 0 ? "BATTERY_TEMP" : "CHARGE"));
        } else if (strncmp(message, "BRAKE", 5) == 0) {
            v->manual_brake = true;
            v->media_on = false;
            fprintf(log, "CONTROL_ACCEPT tick=%u command=BRAKE\n", tick);
        } else if (strncmp(message, "PAUSE", 5) == 0) {
            *paused = true;
            v->paused = true;
            fprintf(log, "CONTROL_ACCEPT tick=%u command=PAUSE\n", tick);
        } else if (strncmp(message, "RESUME", 6) == 0) {
            *paused = false;
            *step_once = false;
            v->paused = false;
            fprintf(log, "CONTROL_ACCEPT tick=%u command=RESUME\n", tick);
        } else if (strncmp(message, "STEP", 4) == 0) {
            if (*paused) {
                *step_once = true;
                fprintf(log, "CONTROL_ACCEPT tick=%u command=STEP\n", tick);
            } else {
                fprintf(log, "CONTROL_REJECT tick=%u command=STEP reason=not_paused\n", tick);
            }
        } else if (strncmp(message, "STOP", 4) == 0) {
            v->manual_stop = true;
            fprintf(log, "CONTROL_ACCEPT tick=%u command=STOP\n", tick);
        } else if (strncmp(message, "RELEASE_STOP", 12) == 0) {
            v->manual_stop = false;
            fprintf(log, "CONTROL_ACCEPT tick=%u command=RELEASE_STOP\n", tick);
        } else if (strncmp(message, "MEDIA ON", 8) == 0) {
            v->media_on = true;
            fprintf(log, "CONTROL_ACCEPT tick=%u command=MEDIA_ON\n", tick);
        } else if (strncmp(message, "MEDIA OFF", 9) == 0) {
            v->media_on = false;
            fprintf(log, "CONTROL_ACCEPT tick=%u command=MEDIA_OFF\n", tick);
        } else if (strncmp(message, "CLEAR_FAULT", 11) == 0) {
            if (v->battery_c <= 60.0) {
                int cleared = clear_faults(v, tick);
                v->manual_stop = false;
                fprintf(log, "CONTROL_ACCEPT tick=%u command=CLEAR_FAULT cleared=%d\n", tick, cleared);
            } else {
                fprintf(log, "CONTROL_REJECT tick=%u command=CLEAR_FAULT reason=temperature_above_60C\n", tick);
            }
        } else if (strncmp(message, "OBD_READ", 8) == 0) {
            write_obd(log, v, tick);
            fprintf(log, "CONTROL_ACCEPT tick=%u command=OBD_READ\n", tick);
        } else {
            fprintf(log, "CONTROL_REJECT tick=%u reason=invalid_command\n", tick);
        }
        if (changed_input) {
            write_telemetry(telemetry, tick, v, "COMMAND");
            fflush(telemetry);
        }
    }
}

static void write_telemetry(FILE *out, uint32_t tick, const Vehicle *v, const char *status) {
    if (out == NULL) return;
    const double ttc = fused_distance(v) / 10.0;
    const char *names = warning_names(v->warnings);
    fprintf(out, "{\"tick\":%u,\"driver_request_speed\":%.1f,\"requested_speed\":%.1f,\"safety_target_speed\":%.1f,\"speed\":%.1f,\"pwm\":%.1f,"
                 "\"charge\":%.1f,\"battery_temperature\":%.1f,\"coolant_temperature\":%.1f,"
                 "\"state\":\"%s\",\"media\":\"%s\",\"fan\":\"%s\","
                 "\"warning_flags\":%u,\"warnings\":\"%s\",\"faults\":[",
            tick, v->driver_request_kmh, v->requested_kmh, v->requested_kmh, v->speed_kmh, v->pwm, v->charge_pct, v->battery_c, v->coolant_c,
            state_name(v->state), v->media_on ? "ON" : "MUTED", v->fan_on ? "ON" : "OFF",
            v->warnings, names);
    bool first = true;
    for (const FaultNode *fault = v->faults; fault != NULL; fault = fault->next) {
        fprintf(out, "%s\"%s\"", first ? "" : ",", fault->code);
        first = false;
    }
    fprintf(out, "],\"row\":%d,\"col\":%d,\"latitude\":%.4f,\"longitude\":%.4f,"
                 "\"goal_row\":%d,\"goal_col\":%d,\"route\":[",
            v->row, v->col, 12.9340 + 0.0005 * v->row, 77.5340 + 0.0005 * v->col,
            v->goal_row, v->goal_col);
    for (size_t i = 0; i < v->path_len; ++i)
        fprintf(out, "%s[%u,%u]", i == 0 ? "" : ",", v->path[i] / 8, v->path[i] % 8);
    fprintf(out, "],\"obstacle_detected\":%s,\"ttc\":%.3f,\"v2v_warning\":%s,"
                 "\"security_event\":%s,\"simulation_status\":\"%s\"}\n",
            (v->lidar_m > 0.0 && v->camera_m > 0.0 && ttc < 2.0) ? "true" : "false", ttc, v->v2v_until_tick > tick ? "true" : "false",
            (v->warnings & WARN_ATTACK) != 0 ? "true" : "false", status);
    fflush(out);
}

static void control_tick(Vehicle *v, uint32_t tick, FILE *log, const Scenario *scenario) {
    const double previous_speed = v->speed_kmh;
    if (v->manual_stop) {
        v->state = STOPPED;
        v->speed_kmh = 0.0;
        reset_pid(v);
        return;
    }
    v->warnings &= WARN_ATTACK;
    v->fan_on = v->coolant_c >= 90.0 ? true : (v->coolant_c <= 80.0 ? false : v->fan_on);
    const bool battery_fault = v->battery_c > 60.0;
    if (battery_fault) {
        bool had_fault = v->faults != NULL;
        add_fault(v, "P0A7E", tick);
        if (!had_fault) fprintf(log, "FAULT_STORE tick=%u code=P0A7E\n", tick);
        v->warnings |= WARN_OVERHEAT;
        v->state = STOPPED;
        v->speed_kmh = 0.0;
        reset_pid(v);
    }
    if (tick == 60 || tick == 65) {
        if (v->battery_c > 60.0) {
            fprintf(log, "FAULT_CLEAR_REJECT tick=%u battery=%.1f reason=temperature_above_60C\n", tick, v->battery_c);
        } else if (v->faults != NULL) {
            v->clear_request = true;
            int cleared = clear_faults(v, tick);
            fprintf(log, "FAULT_CLEAR_ACCEPT tick=%u battery=%.1f cleared=%d\n", tick, v->battery_c, cleared);
        } else {
            fprintf(log, "FAULT_CLEAR_REJECT tick=%u battery=%.1f reason=no_active_fault\n", tick, v->battery_c);
        }
    }
    if (tick == 65 && v->battery_c <= 60.0 && v->faults == NULL) {
        v->state = CRUISE;
        v->speed_kmh = 0.0;
        reset_pid(v);
        fprintf(log, "SAFETY_RESUME tick=%u reason=battery_at_or_below_60C\n", tick);
    }
    const bool battery_latched = battery_fault || v->faults != NULL;
    const double collision_time = fused_distance(v) / scenario->closing_speed_mps;
    const bool sensor_obstacle_active = tick >= (uint32_t)scenario->obstacle_start_tick &&
                                 tick < (uint32_t)scenario->obstacle_clear_tick && collision_time < 2.0;
    const bool obstacle_active = sensor_obstacle_active || v->manual_brake;
    const bool v2v_active = v->v2v_until_tick > tick;
    const bool low_battery = v->charge_pct < scenario->low_battery_limit_percent;
    if (!battery_latched && !v2v_active && v->state == SLOW) {
        v->state = CRUISE;
        reset_pid(v);
    }
    /* Explicit arbitration order: battery fault > obstacle > V2V > low battery > driver request. */
    if (!battery_latched && obstacle_active) {
        v->state = BRAKE;
        v->warnings |= WARN_OBSTACLE;
        v->media_on = false;
        if (sensor_obstacle_active) {
            fprintf(log, "SENSOR_FUSION tick=%u lidar=%.2f camera=%.2f fused=%.2f ttc=%.3f result=BRAKE\n",
                    tick, v->lidar_m, v->camera_m, fused_distance(v), collision_time);
        }
    } else if (!battery_latched && v2v_active && v->state != BRAKE) {
        v->state = SLOW;
        v->requested_kmh = 20.0;
        v->warnings |= WARN_V2V;
    } else if (!battery_latched && low_battery && v->state != SLOW && v->state != BRAKE) {
        v->state = CRUISE;
        v->requested_kmh = fmin(v->driver_request_kmh, scenario->low_battery_speed_kmh);
        v->warnings |= WARN_LOW_BATTERY;
    } else if (!battery_latched && v->state != SLOW && v->state != BRAKE) {
        v->state = CRUISE;
        v->requested_kmh = v->driver_request_kmh;
    }
    if (low_battery) v->warnings |= WARN_LOW_BATTERY;
    if (v->charge_pct <= 0.0 && !battery_latched) {
        v->state = STOPPED;
        v->speed_kmh = 0.0;
        reset_pid(v);
        fprintf(log, "SAFETY_STOP tick=%u reason=zero_battery\n", tick);
    }
    if (v->state == BRAKE) {
        v->speed_kmh = fmax(0.0, v->speed_kmh - 20.0);
        reset_pid(v);
        double recovered = fmax(0.0, (previous_speed - v->speed_kmh) * 0.02);
        v->charge_pct = fmin(100.0, v->charge_pct + recovered);
        if (recovered > 0.0) fprintf(log, "REGEN tick=%u speed_lost=%.1f recovered_charge=%.3f charge=%.3f\n", tick, previous_speed - v->speed_kmh, recovered, v->charge_pct);
        if (!sensor_obstacle_active) { v->state = CRUISE; v->media_on = true; }
        v->manual_brake = false;
    } else if (v->state == SLOW) {
        if (v->speed_kmh > 20.0) v->speed_kmh = fmax(20.0, v->speed_kmh - 30.0);
        else if (v->speed_kmh > 0.0) v->speed_kmh = 20.0;
        reset_pid(v);
        v->requested_kmh = 20.0;
        if (v2v_active) fprintf(log, "V2V_SPEED tick=%u speed=%.1f target=20.0\n", tick, v->speed_kmh);
    } else if (v->state == STOPPED) {
        v->speed_kmh = 0.0;
        reset_pid(v);
    } else if (low_battery && v->speed_kmh > scenario->low_battery_speed_kmh) {
        v->speed_kmh = fmax(scenario->low_battery_speed_kmh, v->speed_kmh - 10.0);
        reset_pid(v);
    } else if (v->state != STOPPED) {
        pid_step(v, v->requested_kmh);
    }
    /* 100 A for 10 s from a 50 Ah pack = 0.5556 percentage points. */
    if (v->speed_kmh > 0.0 && v->state != STOPPED) {
        const double charge_used_pct = (100.0 * 10.0 / 3600.0) / 50.0 * 100.0;
        v->charge_pct = fmax(0.0, v->charge_pct - charge_used_pct);
    }
    if (v->speed_kmh > 80.0) v->warnings |= WARN_HIGH_SPEED;
}

static int receive_tick(int fd, Vehicle *v, uint32_t tick, FrameHandler *handlers, FILE *log) {
    uint8_t frame_counts[256] = {0};
    for (;;) {
        CanFrame frame;
        fd_set ready;
        FD_ZERO(&ready);
        FD_SET(fd, &ready);
        struct timeval timeout = {.tv_sec = 0, .tv_usec = 250000};
        int selected = select(fd + 1, &ready, NULL, NULL, &timeout);
        if (selected == 0) {
            fprintf(log, "SAFETY_STOP tick=%u reason=sensor_heartbeat_timeout timeout_ms=250\n", tick);
            v->state = STOPPED; v->speed_kmh = 0.0; reset_pid(v);
            return -1;
        }
        if (selected < 0) {
            fprintf(log, "SAFETY_STOP tick=%u reason=sensor_select_failure errno=%d\n", tick, errno);
            v->state = STOPPED; v->speed_kmh = 0.0; reset_pid(v);
            return -1;
        }
        ssize_t bytes = read(fd, &frame, sizeof(frame));
        if (bytes != (ssize_t)sizeof(frame)) {
            fprintf(log, "SAFETY_STOP tick=%u reason=missing_sensor_heartbeat read_bytes=%zd\n", tick, bytes);
            v->state = STOPPED; v->speed_kmh = 0.0; v->pwm = 0.0;
            return -1;
        }
        if (frame.id == 0x1ff) {
            if (!frame_valid(&frame) || frame.data[0] != (uint8_t)tick) {
                fprintf(log, "SAFETY_STOP tick=%u reason=sensor_heartbeat_mismatch\n", tick);
                v->state = STOPPED; v->speed_kmh = 0.0; v->pwm = 0.0;
                return -1;
            }
            fprintf(log, "SAFETY_HEARTBEAT tick=%u status=ok\n", tick);
            return 0;
        }
        bool unknown_id = !known_id(frame.id);
        int expected = expected_length(frame.id);
        bool invalid_length = frame.length > 8 || (!unknown_id && frame.length != (uint8_t)expected);
        if (invalid_length || unknown_id || !frame_valid(&frame)) {
            fprintf(log, "SECURITY_REJECT tick=%u id=0x%03x reason=%s\n", tick, frame.id,
                    unknown_id ? "unknown_id" : (invalid_length ? "invalid_length" : "bad_checksum"));
            v->warnings |= WARN_ATTACK;
            continue;
        }
        uint8_t count = ++frame_counts[frame.id & 0xffu];
        if (count > 5) {
            fprintf(log, "SECURITY_ALERT tick=%u id=0x%03x reason=flood count=%u\n", tick, frame.id, count);
            v->warnings |= WARN_ATTACK;
        }
        if (handlers[frame.id & 0xffu] != NULL) handlers[frame.id & 0xffu](v, &frame, tick, log);
    }
}

int main(int argc, char **argv) {
    Scenario scenario;
    scenario_defaults(&scenario);
    const char *scenario_path = "scenario.conf";
    bool charge_override = false;
    for (int arg = 1; arg < argc; ++arg) {
        if (strncmp(argv[arg], "--scenario=", 11) == 0) scenario_path = argv[arg] + 11;
        else if (strcmp(argv[arg], "--live") == 0) live_dashboard = true;
        else if (strcmp(argv[arg], "--realtime") == 0) realtime_mode = true;
        else if (!charge_override) { scenario.start_charge_percent = atof(argv[arg]); charge_override = true; }
    }
    (void)scenario_load(&scenario, scenario_path, NULL);
    if (charge_override) {
        /* A command-line charge is an intentional surprise-round override. */
        for (int arg = 1; arg < argc; ++arg) {
        if (strcmp(argv[arg], "--live") != 0 && strcmp(argv[arg], "--realtime") != 0 && strncmp(argv[arg], "--scenario=", 11) != 0) {
                scenario.start_charge_percent = atof(argv[arg]);
                break;
            }
        }
    }
    double start_charge = scenario.start_charge_percent;
    char scenario_error[128] = {0};
    if (scenario_validate(&scenario, scenario_error, sizeof(scenario_error)) != 0 || start_charge <= 0.0) {
        fprintf(stderr, "invalid scenario configuration: %s\n", scenario_error[0] ? scenario_error : "start charge must be > 0");
        return EXIT_FAILURE;
    }
    signal(SIGINT, stop_requested);
    int pipefd[2];
    if (pipe(pipefd) != 0) { perror("pipe"); return EXIT_FAILURE; }
    pid_t child = fork();
    if (child < 0) { perror("fork"); return EXIT_FAILURE; }
    if (child == 0) { close(pipefd[0]); sensor_process(pipefd[1], &scenario); }
    close(pipefd[1]);
    FILE *log = fopen("logs/smartev.log", "w");
    FILE *gps = fopen("logs/gps.csv", "w");
    FILE *telemetry = fopen("logs/telemetry.jsonl", "w");
    if (log == NULL || gps == NULL || telemetry == NULL) {
        perror("logs");
        close(pipefd[0]);
        kill(child, SIGTERM);
        waitpid(child, NULL, 0);
        if (log != NULL) fclose(log);
        if (gps != NULL) fclose(gps);
        if (telemetry != NULL) fclose(telemetry);
        return EXIT_FAILURE;
    }
    fprintf(log, "SCENARIO source=%s duration=%u start_charge=%.1f live_dashboard=%s\n",
            scenario_path, scenario.duration_seconds, start_charge, live_dashboard ? "yes" : "no");
    fputs("tick,row,col,latitude,longitude\n", gps);
    fflush(log);
    fflush(gps);
    fflush(telemetry);
    Vehicle vehicle = {.charge_pct = start_charge, .coolant_c = 25.0, .battery_c = 25.0,
                       .media_on = true, .state = CRUISE, .driver_request_kmh = 40.0,
                       .goal_row = scenario.goal_row, .goal_col = scenario.goal_col};
    initialize_route_map(&vehicle);
    FrameHandler handlers[256] = {0};
    handlers[0x20] = handle_speed; handlers[0x30] = handle_battery; handlers[0x40] = handle_temperature;
    handlers[0x50] = handle_obstacle; handlers[0x60] = handle_road;
    route_plan(&vehicle, log, 0);
    SchedulerTask tasks[] = {
        {"route_gps", (uint32_t)scenario.gps_period, 0, task_route_gps},
        {"dashboard", (uint32_t)scenario.dashboard_period, 0, task_dashboard},
        {"obd_read", SIM_SECONDS, 60, task_obd}
    };
    const size_t task_count = sizeof(tasks) / sizeof(tasks[0]);
    int udp = socket(AF_INET, SOCK_DGRAM, 0);
    int control = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in address = {.sin_family = AF_INET, .sin_port = htons(V2V_PORT), .sin_addr.s_addr = htonl(INADDR_LOOPBACK)};
    if (udp < 0) {
        fprintf(log, "NETWORK_ERROR operation=socket errno=%d\n", errno);
        fclose(gps); fclose(log); close(pipefd[0]); kill(child, SIGTERM); waitpid(child, NULL, 0);
        return EXIT_FAILURE;
    }
    int reuse = 1;
    if (setsockopt(udp, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse)) < 0 ||
        bind(udp, (struct sockaddr *)&address, sizeof(address)) < 0 || fcntl(udp, F_SETFL, O_NONBLOCK) < 0) {
        fprintf(log, "NETWORK_ERROR operation=setup errno=%d\n", errno);
        close(udp); fclose(gps); fclose(log); close(pipefd[0]); kill(child, SIGTERM); waitpid(child, NULL, 0);
        return EXIT_FAILURE;
    }
    if (control >= 0) {
        struct sockaddr_in control_address = {.sin_family = AF_INET, .sin_port = htons(CONTROL_PORT), .sin_addr.s_addr = htonl(INADDR_LOOPBACK)};
        if (bind(control, (struct sockaddr *)&control_address, sizeof(control_address)) < 0 || fcntl(control, F_SETFL, O_NONBLOCK) < 0) {
            fprintf(log, "CONTROL_ERROR operation=setup errno=%d\n", errno);
            close(control);
            control = -1;
        }
    }
    uint32_t ticks_completed = 0;
    bool paused = false;
    bool step_once = false;
    for (uint32_t tick = 0; tick < scenario.duration_seconds && running; ++tick) {
        for (;;) {
            receive_control_commands(control, &vehicle, tick, log, &paused, &step_once, telemetry);
            if (!paused || step_once || !running) break;
            vehicle.paused = true;
            write_telemetry(telemetry, tick == 0 ? 0 : tick - 1, &vehicle, "PAUSED");
            fflush(log);
            usleep(100000);
        }
        if (!running) break;
        const bool stepped = step_once;
        step_once = false;
        if (receive_tick(pipefd[0], &vehicle, tick, handlers, log) != 0) break;
        if (tick == 25) route_plan(&vehicle, log, tick);
        if (udp >= 0) {
            char message[32] = {0};
            struct sockaddr_in sender = {0};
            socklen_t sender_length = sizeof(sender);
            ssize_t n = recvfrom(udp, message, sizeof(message), 0, (struct sockaddr *)&sender, &sender_length);
            bool local_sender = sender.sin_family == AF_INET && sender.sin_addr.s_addr == htonl(INADDR_LOOPBACK);
            if (n > 0 && local_sender) {
                if (n == 5 && memcmp(message, "BRAKE", 5) == 0) {
                    vehicle.v2v_until_tick = tick + (uint32_t)scenario.v2v_duration_seconds;
                    fprintf(log, "V2V_ACCEPT tick=%u message=BRAKE until=%u\n", tick, vehicle.v2v_until_tick);
                } else fprintf(log, "V2V_DROP tick=%u reason=exact_message_validation length=%zd\n", tick, n);
            } else if (n > 0) fprintf(log, "V2V_DROP tick=%u reason=non_loopback_sender\n", tick);
        }
        control_tick(&vehicle, tick, log, &scenario);
        run_scheduler(tasks, task_count, &vehicle, tick, log, gps, &scenario);
        vehicle.paused = false;
        write_telemetry(telemetry, tick, &vehicle,
                        paused || stepped ? "PAUSED" : (vehicle.manual_stop || vehicle.state == STOPPED ? "STOPPED" : "RUNNING"));
        fflush(log);
        fflush(gps);
        ticks_completed++;
        if (stepped) {
            paused = true;
            vehicle.paused = true;
        }
        if (realtime_mode) sleep(1);
    }
    bool simulation_completed = running && ticks_completed == scenario.duration_seconds;
    write_telemetry(telemetry, ticks_completed == 0 ? 0 : ticks_completed - 1, &vehicle,
                    simulation_completed ? "COMPLETED" : (paused ? "PAUSED" : "STOPPED"));
    close(pipefd[0]); close(udp); if (control >= 0) close(control);
    if (waitpid(child, NULL, 0) < 0) simulation_completed = false;
    fprintf(log, "SUMMARY final_state=%s final_speed=%.1f charge=%.1f row=%d col=%d\n", state_name(vehicle.state), vehicle.speed_kmh, vehicle.charge_pct, vehicle.row, vehicle.col);
    free_faults(&vehicle); fclose(telemetry); fclose(gps); fclose(log);
    return simulation_completed ? EXIT_SUCCESS : EXIT_FAILURE;
}
