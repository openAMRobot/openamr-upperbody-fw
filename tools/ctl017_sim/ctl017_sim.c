/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 OpenAMRobot (Botshare LTD)
 *
 * SocketCAN harness of the CTL-017 lift node (Linux only).
 *
 * It runs ctl017_node (CANopen, monitor, aux outputs, no motion module) on
 * a vcan interface. The board inputs come from a scripted model fed on
 * stdin (see apply_line); there is no plant model and nothing moves by
 * itself. It checks the wire behaviour (NMT, heartbeat, SDO, PDO, EMCY,
 * cmd_result, monitor) against a real SocketCAN stack. The config values
 * are TEST VALUES given on the command line; there are no defaults.
 *
 *   ctl017_sim --iface vcan0 --base-node 1 --hb-ms 100 --hbc-ms 300 \
 *              --inhibit 100 --event-ms 100 --rpdo1-ms 300 \
 *              --product 0x11 --revision 0x10000 [--duration-s 5]
 */
#include <errno.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "ctl017/ctl017_node.h"
#ifdef CTL017_LIFT_MOTION
#include "ctl017/ifx007t_drive.h"
#include "ctl017/lift_motion_core.h"
#include "sim_plant.h"
#endif

static volatile sig_atomic_t stop_flag;

static void on_signal(int s)
{
    (void)s;
    stop_flag = 1;
}

static uint32_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u);
}

static int open_can(const char *iface)
{
    int fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0) {
        perror("socket");
        return -1;
    }
    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    strncpy(ifr.ifr_name, iface, IFNAMSIZ - 1);
    if (ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
        perror("SIOCGIFINDEX");
        close(fd);
        return -1;
    }
    struct sockaddr_can addr;
    memset(&addr, 0, sizeof(addr));
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("bind");
        close(fd);
        return -1;
    }
    return fd;
}

static bool can_send(void *ctx, const co_frame_t *f)
{
    int fd = *(int *)ctx;
    struct can_frame cf;
    memset(&cf, 0, sizeof(cf));
    cf.can_id = f->id;
    cf.can_dlc = f->dlc;
    memcpy(cf.data, f->data, f->dlc);
    return write(fd, &cf, sizeof(cf)) == (ssize_t)sizeof(cf);
}

static unsigned long num(const char *s)
{
    return strtoul(s, NULL, 0);
}

static ctl017_node_t node;
static ctl017_board_inputs_t inp;
static bool bus_off;

#ifdef CTL017_LIFT_MOTION
/* Lane H build: the lift motion core runs and a kinematic plant
 * (sim_plant.c, from #15) closes the loop between the IFX007T pins and the
 * board inputs. Extra stdin lines:
 *   mpower <0|1>          motor supply present
 *   force <lo|up> <0|1>   force an end switch input active
 *   testparams 1          write the TEST VALUES of every lift parameter
 * The Hall counter, end switches, IS and motor sense then come from the
 * plant; hall/ramp/limit/noise lines are ignored. */
static ctl017_motion_core_t motion_core;
static sim_plant_t plant;

/* Test values for every deploy-required parameter (same role as
 * write_params() in tests/ctl017_motion/test_motion_node.c). They are
 * written directly, not over SDO: the vcan test checks the motion over the
 * wire, not the parameter objects. Not hardware values. */
static void sim_test_params(ctl017_lift_params_t *p)
{
    p->stop_pos_um[0] = 5000;
    p->stop_pos_um[1] = 180000;
    p->stop_pos_um[2] = 355000;
    p->hall_nm_per_count = plant.um_per_count * 1000;
    p->stop_tol_um = 2000;
    p->xcheck_tol_um = 2000;
    p->sensor_overrun_um = 1000;
    p->duty_move_permille = 1000;
    p->duty_homing_permille = 500;
    p->move_speed_um_s = plant.speed_um_s;
    p->homing_speed_um_s = plant.speed_um_s / 2;
    p->hall_window_ms = 100;
    p->hall_start_grace_ms = 300;
    p->move_rate_min_cps = 250;
    p->move_rate_max_cps = 800;
    p->homing_rate_min_cps = 100;
    p->homing_rate_max_cps = 400;
    p->stall_ms = 200;
    p->wrong_dir_counts = 5;
    p->travel_timeout_factor_pct = 150;
    p->travel_timeout_margin_ms = 1000;
    p->overcurrent_ma = 5000;
    p->overcurrent_ms = 50;
    p->inrush_blank_ms = 100;
    p->sensor_debounce_ms = 10;
    p->standstill_quiet_ms = 50;
    p->standstill_timeout_ms = 500;
    p->end_switches_wired = true;
    p->stop_mode_brake = true;
    p->mon.hall_edge_mode = CTL017_HALL_EDGES_X1;
    p->mon.hall_direction = 1;
    p->mon.hall_jump_max_counts = 10;
    p->mon.isense_ma_per_v = 1000;
    p->mon.isense_max_ma = 10000;
    p->motion.switch_distance_um = (int32_t)(plant.travel_nm / 1000);
    p->motion.backoff_um = 10000;
    p->motion.ramp_ms = 100;
    p->motion.neutral_ms = 20;
    p->motion.ref_min_run_counts = 3;
    p->motion.duty_supervisor = 2;
}
#endif

/* Board input model, driven by lines on stdin (one command per line):
 *   hall <delta>          add delta to the Hall counter at once
 *   ramp <delta> <ms>     add delta spread evenly over ms (one count steps)
 *   stop <0..2> <0|1>     raw stop sensor level
 *   limit <lo|up> <0|1>   raw end switch level
 *   hsup <0|1>            Hall supply good
 *   isense <mV>           current sense pin voltage
 *   supply <mV>           supply pin voltage
 *   busoff <0|1>          report bus-off from the board
 *   noise <n>             n random single-count back-and-forth glitches
 * Unknown lines are ignored. No lift moves by itself: the model only
 * changes what the test tells it to. */
static int32_t ramp_left;
static uint32_t ramp_ms_left;
static uint32_t noise_left;

static void apply_line(char *line)
{
    char a[16] = {0};
    long x = 0, y = 0;
    int n = sscanf(line, "%15s %ld %ld", a, &x, &y);
    /* "limit lo 1" and "force up 1" have a word as their first argument,
     * so n is 1 for them; they parse their own arguments below. */
    if (n < 1 || (n < 2 && strcmp(a, "limit") != 0 && strcmp(a, "force") != 0)) {
        return;
    }
    if (strcmp(a, "hall") == 0) {
        inp.hall_counter += (uint32_t)(int32_t)x;
    } else if (strcmp(a, "ramp") == 0 && n == 3 && y > 0) {
        ramp_left = (int32_t)x;
        ramp_ms_left = (uint32_t)y;
    } else if (strcmp(a, "stop") == 0 && n == 3 && x >= 0 && x < 3) {
        inp.stop_raw[x] = y != 0;
    } else if (strcmp(a, "limit") == 0) {
        char w[8] = {0};
        long v = 0;
        if (sscanf(line, "%*s %7s %ld", w, &v) == 2) {
            if (strcmp(w, "lo") == 0) {
                inp.lower_limit_raw = v != 0;
            } else if (strcmp(w, "up") == 0) {
                inp.upper_limit_raw = v != 0;
            }
        }
    } else if (strcmp(a, "hsup") == 0) {
        inp.hall_supply_ok = x != 0;
    } else if (strcmp(a, "isense") == 0) {
        inp.isense_valid = true;
        inp.isense_mv = (uint16_t)x;
    } else if (strcmp(a, "supply") == 0) {
        inp.supply_valid = true;
        inp.supply_mv = (uint16_t)x;
    } else if (strcmp(a, "busoff") == 0) {
        bus_off = x != 0;
    } else if (strcmp(a, "noise") == 0 && x > 0) {
        noise_left = (uint32_t)x * 2u;
    }
#ifdef CTL017_LIFT_MOTION
    else if (strcmp(a, "mpower") == 0) {
        plant.motor_power = x != 0;
    } else if (strcmp(a, "testparams") == 0 && x == 1) {
        sim_test_params(&node.app.params);
    } else if (strcmp(a, "force") == 0) {
        char w[8] = {0};
        long v = 0;
        if (sscanf(line, "%*s %7s %ld", w, &v) == 2) {
            if (strcmp(w, "lo") == 0) {
                plant.force_lower = v != 0;
            } else if (strcmp(w, "up") == 0) {
                plant.force_upper = v != 0;
            }
        }
    }
#endif
}

static void model_tick(void)
{
#ifdef CTL017_LIFT_MOTION
    ctl017_ifx007t_pins_t pins = ctl017_ifx007t_map(ctl017_node_drive(&node));
    sim_plant_step(&plant, &pins);
    sim_plant_inputs(&plant, &inp);
    return;
#endif
    if (ramp_ms_left > 0u) {
        int32_t step = ramp_left / (int32_t)ramp_ms_left;
        inp.hall_counter += (uint32_t)step;
        ramp_left -= step;
        ramp_ms_left--;
    }
    if (noise_left > 0u) {
        inp.hall_counter += (noise_left & 1u) ? (uint32_t)-1 : 1u;
        noise_left--;
    }
}

int main(int argc, char **argv)
{
    const char *iface = "vcan0";
    double duration_s = 0;
#ifdef CTL017_LIFT_MOTION
    long start_um = 100000;
#endif
    ctl017_app_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    for (int i = 1; i + 1 < argc; i += 2) {
        const char *k = argv[i];
        const char *v = argv[i + 1];
        if (strcmp(k, "--iface") == 0) {
            iface = v;
        } else if (strcmp(k, "--duration-s") == 0) {
            duration_s = atof(v);
        } else if (strcmp(k, "--base-node") == 0) {
            cfg.base_node_id = (uint8_t)num(v);
        } else if (strcmp(k, "--hb-ms") == 0) {
            cfg.hb_producer_ms = (uint16_t)num(v);
        } else if (strcmp(k, "--hbc-ms") == 0) {
            cfg.hb_consumer_ms = (uint16_t)num(v);
        } else if (strcmp(k, "--inhibit") == 0) {
            cfg.tpdo_inhibit_100us[0] = cfg.tpdo_inhibit_100us[1] = (uint16_t)num(v);
        } else if (strcmp(k, "--event-ms") == 0) {
            cfg.tpdo_event_ms[0] = cfg.tpdo_event_ms[1] = (uint16_t)num(v);
        } else if (strcmp(k, "--rpdo1-ms") == 0) {
            cfg.rpdo1_event_timer_ms = (uint16_t)num(v);
        } else if (strcmp(k, "--product") == 0) {
            cfg.product_code = (uint32_t)num(v);
        } else if (strcmp(k, "--revision") == 0) {
            cfg.revision = (uint32_t)num(v);
#ifdef CTL017_PERMIT_OD
        } else if (strcmp(k, "--permit-ms") == 0) {
            cfg.permit_event_timer_ms = (uint16_t)num(v);
#endif
#ifdef CTL017_LIFT_MOTION
        } else if (strcmp(k, "--plant-start-um") == 0) {
            start_um = strtol(v, NULL, 0);
#endif
        } else {
            fprintf(stderr, "unknown option %s\n", k);
            return 2;
        }
    }
    int fd = open_can(iface);
    if (fd < 0) {
        return 1;
    }
    signal(SIGTERM, on_signal);
    signal(SIGINT, on_signal);
    signal(SIGPIPE, SIG_IGN);
    memset(&inp, 0, sizeof(inp));
    inp.hall_supply_known = true;
    inp.hall_supply_ok = true;
#ifdef CTL017_LIFT_MOTION
    sim_plant_init(&plant, (int64_t)start_um * 1000);
    sim_plant_inputs(&plant, &inp);
    ctl017_motion_ops_t motion_ops = ctl017_motion_core_ops(&motion_core);
    const ctl017_motion_ops_t *mops = &motion_ops;
#else
    const ctl017_motion_ops_t *mops = NULL;
#endif
    ctl017_app_result_t r = ctl017_node_init(&node, &cfg, can_send, &fd, mops, 32, now_ms());
#ifdef CTL017_LIFT_MOTION
    ctl017_app_set_params_validator(&node.app, ctl017_motion_node_params_valid, NULL);
#endif
    if (r != CTL017_APP_OK) {
        fprintf(stderr, "ctl017_node_init: %s, staying silent\n",
                r == CTL017_APP_NOT_CONFIGURED ? "not configured" : "OD error");
    }
    char lbuf[256];
    size_t llen = 0;
    bool stdin_open = true;
    uint32_t t0 = now_ms();
    uint32_t last_tick = t0;
    while (!stop_flag && (duration_s <= 0 || (now_ms() - t0) < (uint32_t)(duration_s * 1000.0))) {
        struct pollfd p[2] = {{fd, POLLIN, 0}, {stdin_open ? 0 : -1, POLLIN, 0}};
        int n = poll(p, 2, 1);
        /* 1 ms tick, caught up if the loop was late. Done before a frame is
         * delivered so that frames and steps share one time base: a frame
         * stamped with the wall clock ahead of the last step made the next
         * step look like time going backwards (F07 in the lane H build). */
        uint32_t now = now_ms();
        while ((uint32_t)(now - last_tick) >= 1u) {
            last_tick++;
            model_tick();
            ctl017_node_step(&node, &inp, bus_off, last_tick);
        }
        if (n > 0 && (p[0].revents & POLLIN) != 0) {
            struct can_frame cf;
            if (read(fd, &cf, sizeof(cf)) == (ssize_t)sizeof(cf)) {
                co_frame_t f;
                memset(&f, 0, sizeof(f));
                f.ext = (cf.can_id & CAN_EFF_FLAG) != 0u;
                f.rtr = (cf.can_id & CAN_RTR_FLAG) != 0u;
                f.id = cf.can_id & (f.ext ? CAN_EFF_MASK : CAN_SFF_MASK);
                f.dlc = cf.can_dlc;
                memcpy(f.data, cf.data, sizeof(f.data));
                ctl017_node_rx(&node, &f, last_tick);
            }
        }
        if (n > 0 && stdin_open && (p[1].revents & (POLLIN | POLLHUP)) != 0) {
            ssize_t k = read(0, &lbuf[llen], sizeof(lbuf) - 1u - llen);
            if (k <= 0) {
                stdin_open = false;
            } else {
                llen += (size_t)k;
                lbuf[llen] = '\0';
                char *nl;
                while ((nl = strchr(lbuf, '\n')) != NULL) {
                    *nl = '\0';
                    apply_line(lbuf);
                    size_t used = (size_t)(nl - lbuf) + 1u;
                    memmove(lbuf, nl + 1, llen - used + 1u);
                    llen -= used;
                }
                if (llen == sizeof(lbuf) - 1u) {
                    llen = 0; /* overlong line: dropped */
                }
            }
        } else if (n < 0 && errno != EINTR) {
            perror("poll");
            break;
        }
        if (ctl017_app_rx_view(&node.app)->link.reset_node_requested) {
            (void)ctl017_node_init(&node, &cfg, can_send, &fd, mops, 32, last_tick);
#ifdef CTL017_LIFT_MOTION
            ctl017_app_set_params_validator(&node.app, ctl017_motion_node_params_valid, NULL);
#endif
        }
    }
    close(fd);
    return 0;
}
