/*
 * rpi-max-boost: low-overhead userspace CPU maximum-frequency governor.
 *
 * Every 100 ms, sample aggregate CPU utilization from /proc/stat and clamp
 * scaling_max_freq according to a precomputed 5% reduction table.
 *
 * The maximum reduction endpoint is calculated once at startup:
 *
 *     uncapped       = cpuinfo_max_freq
 *     full_load_cap  = uncapped - 400 MHz
 *
 * Reduction starts at a knee derived from the runtime step count. The startup
 * table has one entry per reduction step, and each entry is the exact OPP that
 * will be written. Writes are limited by a 2x sample interval minimum dwell.
 *
 * Upward OPP changes are stepped one OPP per dwell; downward changes are
 * applied directly. The single-core >95% trigger is intentionally disabled.
 *
 * At startup it sets scaling_min_freq=500000 and selects the governor chosen
 * with --governor (default conservative). For conservative it sets
 * up_threshold=50 and sampling_rate=sample/3; for schedutil it sets
 * rate_limit_us=sample/3. No state is restored on exit.
 */

#define _GNU_SOURCE

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <inttypes.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <sys/prctl.h>
#include <sys/types.h>

#ifndef REDUCTION_STEPS
#define REDUCTION_STEPS         5u
#endif

#define MAX_REDUCTION_STEPS     10u
#define REDUCTION_STEP_PERCENT  10u
#define DEFAULT_FREQ_STEP_MHZ   100u
#define MAX_FREQ_STEP_MHZ       1000u
#define TABLE_CAPACITY          (MAX_REDUCTION_STEPS + 1u)
#define BASIS_POINTS_PER_STEP   (REDUCTION_STEP_PERCENT * 100u)

#define DEFAULT_SAMPLE_MS       50u
#define NS_PER_MS               1000000ull
#define MAX_SAMPLE_MS           3600000u
#define DEFAULT_DWELL_MULT      1u
#define MAX_DWELL_MULT          100u
#define UV_STEP_MS              1000u
#define MAX_UV_STEPS            20u
#define GOVERNOR_MIN_RATE_US 8000u
#define STARTUP_MIN_FREQ_KHZ 500000u
#define DEFAULT_POLICY_DIR      "/sys/devices/system/cpu/cpufreq/policy0"
#define PATH_BUF_SIZE           512u
#define STAT_BUF_SIZE           128u
#define FREQ_BUF_SIZE           1024u
#define MAX_FREQS               64u

#define POWER_FREQ_MIN_KHZ      500000u
#define POWER_FREQ_MAX_KHZ      3500000u
#define POWER_FREQ_STEP_KHZ     100000u
#define POWER_FREQ_COUNT        31u
#define POWER_BUCKETS           101u
#define DEFAULT_POWER_LIMIT_MW  0u
#define POWER_LIMIT_MAX_MW      100000u
#define POWER_LOW_CONFIRM       3u
#define DEFAULT_POWER_SAMPLE_HZ 0u
#define MAX_POWER_SAMPLE_HZ     1000u
#define VCGENCMD_PATH           "/usr/bin/vcgencmd"
#define POWER_HYSTERESIS_DIV    20u
#define POWER_CAL_MAX           512u
#define POWER_CAL_PATH          "/etc/rpi-max-boost-power.csv"
#define PID_PATH                "/run/rpi-max-boost.pid"
#define LOG_PATH                "/var/log/rpi-max-boost.log"
#define OLD_PROC_NAME           "rpi_max_boost"
#define NEW_PROC_NAME           "rpi-max-boost"

_Static_assert(REDUCTION_STEPS >= 1u && REDUCTION_STEPS <= 10u,
               "REDUCTION_STEPS must be between 1 and 10");

struct cpu_sample {
    uint64_t idle;
    uint64_t total;
};

struct power_cal_point {
    uint32_t freq_khz;
    uint32_t usage_bp;
    uint16_t power_mw;
};

struct governor {
    int stat_fd;
    int max_fd;
    int cur_freq_fd;
    uint32_t uncapped_khz;
    uint32_t full_load_cap_khz;
    uint32_t scaling_min_khz;
    uint32_t initial_max_khz;
    uint32_t target_lut[TABLE_CAPACITY];
    uint32_t opps[MAX_FREQS];
    size_t opp_count;
    uint32_t last_written_khz;
    uint64_t last_write_ns;
    uint32_t power_limit_mw;
    uint32_t power_target_khz;
    unsigned int low_power_count;
    uint16_t power_lut[POWER_FREQ_COUNT][POWER_BUCKETS];
    unsigned int power_sample_hz;
    uint64_t power_sample_ns;
    uint64_t next_power_sample_ns;
    uint32_t measured_power_mw;
    bool measured_power_valid;
    unsigned int steps;
    unsigned int knee_percent;
    uint32_t freq_step_khz;
    uint32_t max_reduction_khz;
    size_t table_size;
    uint64_t sample_ns;
    unsigned int dwell_mult;
    uint64_t dwell_ns;
    unsigned int uv_steps;
    int uv_fd;
    uint32_t uv_cap_khz;
    uint64_t uv_next_drop_ns;
    uint64_t uv_hold_until_ns;
    bool dry_run;
    bool verbose;
};

static volatile sig_atomic_t stop_requested;

static void handle_stop_signal(int signo)
{
    (void)signo;
    stop_requested = 1;
}

static void print_usage(FILE *out, const char *prog)
{
    fprintf(out,
            "Usage: %s [OPTIONS]\n"
            "\n"
            "Dynamically clamp CPU scaling_max_freq on a fixed sample interval.\n"
            "\n"
            "  -P, --policy-dir DIR  cpufreq policy directory\n"
            "                        (default: %s)\n"
            "  -s, --steps N         reduction steps, 0..10 (default: %u; 0 disables\n"
            "                        load-based reduction)\n"
            "  -f, --freq-step MHZ   frequency reduction per step (default: %u)\n"
            "  -t, --sample-ms N     sample interval in milliseconds (default: %u)\n"
            "  -l, --power-limit MW  CPU power limit in mW, 0 disables (default: %u)\n"
            "  -p, --power-sample-hz HZ  sample real CPU power from the PMIC at HZ\n"
            "                        (default: %u; 0 uses the lookup power table)\n"
            "  -n, --dry-run         read and compute, but do not write sysfs\n"
            "  -v, --verbose         print startup table and target changes\n"
            "  -F, --foreground      stay in the foreground (default: daemonize)\n"
            "  -u, --uv-backoff[=N]  under-voltage backoff, N steps/s\n"
            "                        (0..%u, default 1 when omitted)\n"
            "  -g, --governor NAME   conservative (default), schedutil, "
            "performance\n"
            "  -d, --dwell-mult N    write dwell = N x sample-ms, 1..100 "
            "(default %u)\n"
            "  -h, --help            show this help\n"
            "\n"
            "At startup: scaling_min_freq=500000 and the selected governor\n"
            "(default conservative). For conservative: up_threshold=50 and\n"
            "sampling_rate=sample_interval/3. For schedutil: "
            "rate_limit_us=sample_interval/3.\n"
            "No restore on exit.\n",
            prog, DEFAULT_POLICY_DIR, (unsigned int)REDUCTION_STEPS,
            (unsigned int)DEFAULT_FREQ_STEP_MHZ,
            (unsigned int)DEFAULT_SAMPLE_MS,
            (unsigned int)DEFAULT_POWER_LIMIT_MW,
            (unsigned int)DEFAULT_POWER_SAMPLE_HZ,
            (unsigned int)MAX_UV_STEPS,
            (unsigned int)DEFAULT_DWELL_MULT);
}

static int parse_steps(const char *arg, unsigned int *steps_out)
{
    char *end;
    unsigned long value;

    errno = 0;
    value = strtoul(arg, &end, 10);
    if (errno != 0 || end == arg || *end != '\0' ||
        value > MAX_REDUCTION_STEPS) {
        return -1;
    }

    *steps_out = (unsigned int)value;
    return 0;
}

static int parse_freq_step(const char *arg, unsigned int *freq_step_mhz_out)
{
    char *end;
    unsigned long value;

    errno = 0;
    value = strtoul(arg, &end, 10);
    if (errno != 0 || end == arg || *end != '\0' ||
        value < 1 || value > MAX_FREQ_STEP_MHZ) {
        return -1;
    }

    *freq_step_mhz_out = (unsigned int)value;
    return 0;
}

static int parse_sample_ms(const char *arg, uint64_t *sample_ns_out)
{
    char *end;
    unsigned long value;

    errno = 0;
    value = strtoul(arg, &end, 10);
    if (errno != 0 || end == arg || *end != '\0' ||
        value < 1 || value > MAX_SAMPLE_MS) {
        return -1;
    }

    *sample_ns_out = (uint64_t)value * NS_PER_MS;
    return 0;
}

static int parse_dwell_mult(const char *arg, unsigned int *out)
{
    char *end;
    unsigned long value;

    errno = 0;
    value = strtoul(arg, &end, 10);
    if (errno != 0 || end == arg || *end != '\0' ||
        value < 1 || value > MAX_DWELL_MULT) {
        return -1;
    }

    *out = (unsigned int)value;
    return 0;
}

static int parse_uv_steps(const char *arg, unsigned int *out)
{
    char *end;
    unsigned long value;

    errno = 0;
    value = strtoul(arg, &end, 10);
    if (errno != 0 || end == arg || *end != '\0' ||
        value > MAX_UV_STEPS) {
        return -1;
    }

    *out = (unsigned int)value;
    return 0;
}

static int parse_power_limit(const char *arg, uint32_t *mw_out)
{
    char *end;
    unsigned long value;

    errno = 0;
    value = strtoul(arg, &end, 10);
    if (errno != 0 || end == arg || *end != '\0' ||
        value > POWER_LIMIT_MAX_MW) {
        return -1;
    }

    *mw_out = (uint32_t)value;
    return 0;
}

static int parse_power_sample_hz(const char *arg, unsigned int *hz_out)
{
    char *end;
    unsigned long value;

    errno = 0;
    value = strtoul(arg, &end, 10);
    if (errno != 0 || end == arg || *end != '\0' ||
        value > MAX_POWER_SAMPLE_HZ) {
        return -1;
    }

    *hz_out = (unsigned int)value;
    return 0;
}

static bool valid_governor(const char *governor);

static int parse_options(int argc, char **argv, const char **policy_dir,
                         unsigned int *steps, unsigned int *freq_step_mhz,
                         uint64_t *sample_ns, uint32_t *power_limit_mw,
                         unsigned int *power_sample_hz,
                         bool *dry_run, bool *verbose, bool *foreground,
                         unsigned int *dwell_mult, unsigned int *uv_steps,
                         const char **governor)
{
    static const struct option long_options[] = {
        {"policy-dir", required_argument, NULL, 'P'},
        {"steps",      required_argument, NULL, 's'},
        {"freq-step",  required_argument, NULL, 'f'},
        {"sample-ms",  required_argument, NULL, 't'},
        {"power-limit", required_argument, NULL, 'l'},
        {"power-sample-hz", required_argument, NULL, 'p'},
        {"dry-run",    no_argument,       NULL, 'n'},
        {"verbose",    no_argument,       NULL, 'v'},
        {"foreground", no_argument,       NULL, 'F'},
        {"dwell-mult", required_argument, NULL, 'd'},
        {"uv-backoff", optional_argument, NULL, 'u'},
        {"governor", required_argument,   NULL, 'g'},
        {"help",       no_argument,       NULL, 'h'},
        {NULL,         0,                 NULL, 0  }
    };
    int opt;
    bool uv_no_value = false;

    opterr = 0;
    while ((opt = getopt_long(argc, argv, "hnvFu::d:g:P:s:f:t:l:p:",
                              long_options, NULL)) != -1) {
        switch (opt) {
        case 'P':
            *policy_dir = optarg;
            break;
        case 'p':
            if (parse_power_sample_hz(optarg, power_sample_hz) < 0) {
                fprintf(stderr,
                        "%s: --power-sample-hz must be an integer from 0 to %u\n",
                        argv[0], (unsigned int)MAX_POWER_SAMPLE_HZ);
                return -1;
            }
            break;
        case 's':
            if (parse_steps(optarg, steps) < 0) {
                fprintf(stderr,
                        "%s: --steps must be an integer from 0 to %u\n",
                        argv[0], (unsigned int)MAX_REDUCTION_STEPS);
                return -1;
            }
            break;
        case 'f':
            if (parse_freq_step(optarg, freq_step_mhz) < 0) {
                fprintf(stderr,
                        "%s: --freq-step must be an integer from 1 to %u MHz\n",
                        argv[0], (unsigned int)MAX_FREQ_STEP_MHZ);
                return -1;
            }
            break;
        case 't':
            if (parse_sample_ms(optarg, sample_ns) < 0) {
                fprintf(stderr,
                        "%s: --sample-ms must be an integer from 1 to %u\n",
                        argv[0], (unsigned int)MAX_SAMPLE_MS);
                return -1;
            }
            break;
        case 'l':
            if (parse_power_limit(optarg, power_limit_mw) < 0) {
                fprintf(stderr,
                        "%s: --power-limit must be an integer from 0 to %u mW\n",
                        argv[0], (unsigned int)POWER_LIMIT_MAX_MW);
                return -1;
            }
            break;
        case 'n':
            *dry_run = true;
            break;
        case 'v':
            *verbose = true;
            break;
        case 'F':
            *foreground = true;
            break;
        case 'd':
            if (parse_dwell_mult(optarg, dwell_mult) < 0) {
                fprintf(stderr,
                        "%s: --dwell-mult must be an integer from 1 to %u\n",
                        argv[0], (unsigned int)MAX_DWELL_MULT);
                return -1;
            }
            break;
        case 'u':
            if (optarg != NULL) {
                if (parse_uv_steps(optarg, uv_steps) < 0) {
                    fprintf(stderr,
                            "%s: --uv-backoff must be 0 to %u steps\n",
                            argv[0], (unsigned int)MAX_UV_STEPS);
                    return -1;
                }
                uv_no_value = false;
            } else {
                *uv_steps = 1;
                uv_no_value = true;
            }
            break;
        case 'g':
            if (!valid_governor(optarg)) {
                fprintf(stderr,
                        "%s: --governor must be conservative, schedutil, "
                        "or performance\n", argv[0]);
                return -1;
            }
            *governor = optarg;
            break;
        case 'h':
            print_usage(stdout, argv[0]);
            return 1;
        default:
            print_usage(stderr, argv[0]);
            return -1;
        }
    }

    if (uv_no_value && optind < argc) {
        const char *arg = argv[optind];

        if (arg[0] >= '0' && arg[0] <= '9') {
            if (parse_uv_steps(arg, uv_steps) < 0) {
                fprintf(stderr,
                        "%s: --uv-backoff must be 0 to %u steps\n",
                        argv[0], (unsigned int)MAX_UV_STEPS);
                return -1;
            }
            optind++;
        }
    }

    if (optind != argc) {
        fprintf(stderr, "%s: unexpected argument: %s\n", argv[0], argv[optind]);
        print_usage(stderr, argv[0]);
        return -1;
    }

    return 0;
}

static int join_path(char *dst, size_t dst_size, const char *dir,
                     const char *name)
{
    int n = snprintf(dst, dst_size, "%s/%s", dir, name);

    if (n < 0 || (size_t)n >= dst_size) {
        errno = ENAMETOOLONG;
        return -1;
    }
    return 0;
}

static int read_u32_file(const char *path, uint32_t *value_out)
{
    char buf[64];
    char *end;
    unsigned long value;
    ssize_t n;
    int fd;

    fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0)
        return -1;

    n = read(fd, buf, sizeof(buf) - 1);
    if (n < 0) {
        int saved = errno;
        close(fd);
        errno = saved;
        return -1;
    }
    close(fd);

    if (n == 0) {
        errno = EINVAL;
        return -1;
    }

    buf[n] = '\0';
    errno = 0;
    value = strtoul(buf, &end, 10);
    if (errno != 0 || end == buf) {
        errno = EINVAL;
        return -1;
    }

    while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n')
        end++;

    if (*end != '\0' || value > UINT32_MAX) {
        errno = EINVAL;
        return -1;
    }

    *value_out = (uint32_t)value;
    return 0;
}

static int read_u32_fd(int fd, uint32_t *value_out)
{
    char buf[64];
    char *end;
    unsigned long value;
    ssize_t n;

    n = pread(fd, buf, sizeof(buf) - 1, 0);
    if (n < 0)
        return -1;
    if (n == 0) {
        errno = EINVAL;
        return -1;
    }

    buf[n] = '\0';
    errno = 0;
    value = strtoul(buf, &end, 10);
    if (errno != 0 || end == buf) {
        errno = EINVAL;
        return -1;
    }

    while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n')
        end++;

    if (*end != '\0' || value > UINT32_MAX) {
        errno = EINVAL;
        return -1;
    }

    *value_out = (uint32_t)value;
    return 0;
}

static int write_all(int fd, const char *buf, size_t len)
{
    size_t off = 0;

    if (lseek(fd, 0, SEEK_SET) < 0)
        return -1;

    while (off < len) {
        ssize_t written = write(fd, buf + off, len - off);

        if (written < 0) {
            if (errno == EINTR)
                continue;
            return -1;
        }
        if (written == 0) {
            errno = EIO;
            return -1;
        }
        off += (size_t)written;
    }

    return 0;
}

static int write_u32_fd(int fd, uint32_t value)
{
    char buf[32];
    size_t len;
    int n;

    n = snprintf(buf, sizeof(buf), "%" PRIu32 "\n", value);
    if (n < 0 || (size_t)n >= sizeof(buf)) {
        errno = EINVAL;
        return -1;
    }
    len = (size_t)n;

    if (pwrite(fd, buf, len, 0) == (ssize_t)len)
        return 0;

    return write_all(fd, buf, len);
}

static int write_str_file(const char *path, const char *value)
{
    char buf[64];
    size_t len;
    int n;
    int fd;
    int rc;

    n = snprintf(buf, sizeof(buf), "%s\n", value);
    if (n < 0 || (size_t)n >= sizeof(buf)) {
        errno = EINVAL;
        return -1;
    }
    len = (size_t)n;

    fd = open(path, O_WRONLY | O_CLOEXEC);
    if (fd < 0)
        return -1;

    if (pwrite(fd, buf, len, 0) == (ssize_t)len)
        rc = 0;
    else
        rc = write_all(fd, buf, len);

    {
        int saved = errno;

        close(fd);
        errno = saved;
    }
    return rc;
}

static int write_u32_file(const char *path, uint32_t value)
{
    int fd;
    int rc;

    fd = open(path, O_WRONLY | O_CLOEXEC);
    if (fd < 0)
        return -1;

    rc = write_u32_fd(fd, value);
    {
        int saved = errno;

        close(fd);
        errno = saved;
    }
    return rc;
}

/*
 * Read the real CPU-cluster power from the PMIC via the firmware mailbox.
 * One vcgencmd call returns both rails (~3 ms).  Returns 0 on any failure so
 * the caller can fall back to the lookup table.
 */
static uint32_t read_core_power_mw(void)
{
    char buf[256];
    FILE *fp;
    double volts = 0.0;
    double amps = 0.0;
    bool have_volts = false;
    bool have_amps = false;

    fp = popen(VCGENCMD_PATH " pmic_read_adc VDD_CORE_V VDD_CORE_A 2>/dev/null",
               "r");
    if (fp == NULL)
        return 0;

    while (fgets(buf, sizeof(buf), fp) != NULL) {
        char *eq = strchr(buf, '=');
        double value;

        if (eq == NULL)
            continue;

        if (strstr(buf, "VDD_CORE_V") != NULL) {
            if (sscanf(eq, "=%lfV", &value) == 1) {
                volts = value;
                have_volts = true;
            }
        } else if (strstr(buf, "VDD_CORE_A") != NULL) {
            if (sscanf(eq, "=%lfA", &value) == 1) {
                amps = value;
                have_amps = true;
            }
        }
    }
    (void)pclose(fp);

    if (!have_volts || !have_amps || volts <= 0.0 || amps < 0.0)
        return 0;

    return (uint32_t)(volts * amps * 1000.0 + 0.5);
}

static int governor_dir_from_policy(const char *policy_dir,
                                    const char *governor,
                                    char *out, size_t out_size)
{
    const char *slash;
    size_t prefix_len;
    size_t governor_len;

    slash = strrchr(policy_dir, '/');
    if (slash == NULL) {
        errno = EINVAL;
        return -1;
    }

    prefix_len = (size_t)(slash - policy_dir);
    governor_len = strlen(governor);
    if (prefix_len + 1u + governor_len + 1u > out_size) {
        errno = ENAMETOOLONG;
        return -1;
    }

    memcpy(out, policy_dir, prefix_len);
    out[prefix_len] = '/';
    memcpy(out + prefix_len + 1u, governor, governor_len + 1u);
    return 0;
}

static bool valid_governor(const char *governor)
{
    return strcmp(governor, "conservative") == 0 ||
           strcmp(governor, "schedutil") == 0 ||
           strcmp(governor, "performance") == 0;
}

static int write_tunable_retry(const char *dir, const char *name,
                               uint32_t value)
{
    char path[PATH_BUF_SIZE];
    unsigned int i;

    for (i = 0; i < 20; i++) {
        struct timespec ts = { 0, 5 * 1000 * 1000 };

        if (join_path(path, sizeof(path), dir, name) == 0 &&
            write_u32_file(path, value) == 0)
            return 0;
        (void)nanosleep(&ts, NULL);
    }
    return -1;
}

static int configure_governor(const char *policy_dir, const char *governor,
                              uint64_t sample_ns, bool dry_run, bool verbose)
{
    char governor_dir[PATH_BUF_SIZE];
    char path[PATH_BUF_SIZE];
    uint32_t rate_us;
    unsigned int i;
    int rc = 0;

    rate_us = (uint32_t)(sample_ns / 3000ull);
    if (rate_us < GOVERNOR_MIN_RATE_US)
        rate_us = GOVERNOR_MIN_RATE_US;

    if (governor_dir_from_policy(policy_dir, governor, governor_dir,
                                 sizeof(governor_dir)) < 0) {
        fprintf(stderr,
                "rpi-max-boost: cannot derive %s governor dir: %s\n",
                governor, strerror(errno));
        return -1;
    }

    if (dry_run) {
        if (verbose) {
            if (strcmp(governor, "conservative") == 0) {
                printf("would set governor: conservative (up_threshold=50 "
                       "sampling_rate=%" PRIu32 " us)\n", rate_us);
            } else if (strcmp(governor, "schedutil") == 0) {
                printf("would set governor: schedutil (rate_limit_us=%"
                       PRIu32 " us)\n", rate_us);
            } else {
                printf("would set governor: %s\n", governor);
            }
        }
        return 0;
    }

    if (join_path(path, sizeof(path), policy_dir, "scaling_governor") < 0 ||
        write_str_file(path, governor) < 0) {
        fprintf(stderr, "rpi-max-boost: cannot set %s governor: %s\n",
                governor, strerror(errno));
        return -1;
    }

    /*
     * The governor tunables directory is created when the governor
     * becomes active.  Retry briefly in case the switch is asynchronous.
     */
    for (i = 0; i < 20; i++) {
        struct timespec ts = { 0, 5 * 1000 * 1000 };

        if (access(governor_dir, F_OK) == 0)
            break;
        (void)nanosleep(&ts, NULL);
    }

    if (strcmp(governor, "conservative") == 0) {
        if (write_tunable_retry(governor_dir, "up_threshold", 50) < 0) {
            fprintf(stderr,
                    "rpi-max-boost: cannot set conservative up_threshold: %s\n",
                    strerror(errno));
            rc = -1;
        }
        if (write_tunable_retry(governor_dir, "sampling_rate", rate_us) < 0) {
            fprintf(stderr,
                    "rpi-max-boost: cannot set conservative sampling_rate: %s\n",
                    strerror(errno));
            rc = -1;
        }
    } else if (strcmp(governor, "schedutil") == 0) {
        if (write_tunable_retry(governor_dir, "rate_limit_us", rate_us) < 0) {
            fprintf(stderr,
                    "rpi-max-boost: cannot set schedutil rate_limit_us: %s\n",
                    strerror(errno));
            rc = -1;
        }
    }

    if (verbose) {
        if (strcmp(governor, "conservative") == 0) {
            printf("governor: conservative (up_threshold=50 sampling_rate=%"
                   PRIu32 " us)\n", rate_us);
        } else if (strcmp(governor, "schedutil") == 0) {
            printf("governor: schedutil (rate_limit_us=%" PRIu32 " us)\n",
                   rate_us);
        } else {
            printf("governor: %s\n", governor);
        }
    }
    return rc;
}

static int parse_cpu_line(const char *buf, struct cpu_sample *sample)
{
    const char *p = buf;
    uint64_t fields[8];
    uint64_t total = 0;
    size_t i;

    if (strncmp(p, "cpu", 3) != 0) {
        errno = EINVAL;
        return -1;
    }
    p += 3;

    for (i = 0; i < 8; i++) {
        uint64_t value = 0;

        while (*p == ' ')
            p++;
        if (*p < '0' || *p > '9') {
            errno = EINVAL;
            return -1;
        }

        do {
            unsigned int digit = (unsigned int)(*p - '0');

            if (value > (UINT64_MAX - digit) / 10u) {
                errno = EOVERFLOW;
                return -1;
            }
            value = value * 10u + digit;
            p++;
        } while (*p >= '0' && *p <= '9');

        fields[i] = value;
    }

    for (i = 0; i < 8; i++)
        total += fields[i];

    sample->idle = fields[3] + fields[4];
    sample->total = total;
    return 0;
}

static int read_cpu_sample(int fd, struct cpu_sample *sample)
{
    char buf[STAT_BUF_SIZE + 1];
    ssize_t n;

    n = pread(fd, buf, STAT_BUF_SIZE, 0);
    if (n < 0)
        return -1;
    if (n == 0) {
        errno = EINVAL;
        return -1;
    }

    buf[n] = '\0';
    return parse_cpu_line(buf, sample);
}

static bool usage_basis_points(const struct cpu_sample *before,
                               const struct cpu_sample *after,
                               uint64_t *usage_out)
{
    uint64_t total_delta;
    uint64_t idle_delta;
    uint64_t busy_delta;
    uint64_t usage;

    if (after->total <= before->total)
        return false;

    total_delta = after->total - before->total;
    idle_delta = after->idle >= before->idle
                 ? after->idle - before->idle
                 : 0;

    if (idle_delta > total_delta)
        idle_delta = total_delta;

    busy_delta = total_delta - idle_delta;
    usage = (busy_delta * 10000u + total_delta / 2u) / total_delta;

    if (usage > 10000u)
        usage = 10000u;

    *usage_out = usage;
    return true;
}

static int read_frequencies(const char *path, uint32_t *freqs,
                            size_t capacity, size_t *count_out)
{
    char buf[FREQ_BUF_SIZE + 1];
    char *p;
    size_t count = 0;
    ssize_t n;
    int fd;

    fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0)
        return -1;

    n = read(fd, buf, FREQ_BUF_SIZE);
    if (n < 0) {
        int saved = errno;
        close(fd);
        errno = saved;
        return -1;
    }
    close(fd);

    if (n == 0) {
        errno = EINVAL;
        return -1;
    }

    buf[n] = '\0';
    p = buf;

    while (*p != '\0') {
        char *end;
        unsigned long value;

        while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')
            p++;
        if (*p == '\0')
            break;

        if (count >= capacity) {
            errno = E2BIG;
            return -1;
        }

        errno = 0;
        value = strtoul(p, &end, 10);
        if (errno != 0 || end == p || value > UINT32_MAX) {
            errno = EINVAL;
            return -1;
        }

        freqs[count++] = (uint32_t)value;
        p = end;
    }

    if (count == 0) {
        errno = EINVAL;
        return -1;
    }

    *count_out = count;
    return 0;
}

static void sort_frequencies(uint32_t *freqs, size_t count)
{
    size_t i;

    for (i = 1; i < count; i++) {
        uint32_t value = freqs[i];
        size_t j = i;

        while (j > 0 && freqs[j - 1] > value) {
            freqs[j] = freqs[j - 1];
            j--;
        }
        freqs[j] = value;
    }
}

static void build_target_lut(struct governor *gov, const uint32_t *freqs,
                             size_t count)
{
    size_t i;

    for (i = 0; i < gov->table_size; i++) {
        uint64_t reduction_khz = (uint64_t)i * gov->freq_step_khz;
        uint32_t cap_khz;
        uint32_t target = freqs[0];
        size_t j;

        if (reduction_khz >= gov->uncapped_khz) {
            cap_khz = gov->scaling_min_khz;
        } else {
            cap_khz = gov->uncapped_khz - (uint32_t)reduction_khz;
            if (cap_khz < gov->scaling_min_khz)
                cap_khz = gov->scaling_min_khz;
        }

        for (j = 0; j < count; j++) {
            if (freqs[j] > cap_khz)
                break;
            target = freqs[j];
        }

        if (target < gov->scaling_min_khz)
            target = gov->scaling_min_khz;
        if (target > gov->uncapped_khz)
            target = gov->uncapped_khz;

        gov->target_lut[i] = target;
    }
}

static uint32_t next_opp_above(const struct governor *gov,
                               uint32_t current_khz,
                               uint32_t desired_khz)
{
    size_t i;

    for (i = 0; i < gov->opp_count; i++) {
        if (gov->opps[i] > current_khz) {
            if (gov->opps[i] <= desired_khz)
                return gov->opps[i];
            break;
        }
    }

    return desired_khz;
}

static uint32_t target_frequency_khz(const struct governor *gov,
                                     uint64_t usage_bp)
{
    uint64_t knee_bp = (uint64_t)gov->knee_percent * 100u;
    size_t index;

    if (usage_bp <= knee_bp) {
        index = 0;
    } else {
        uint64_t delta = usage_bp - knee_bp;
        index = (size_t)((delta + BASIS_POINTS_PER_STEP - 1u)
                         / BASIS_POINTS_PER_STEP);
    }

    if (index >= gov->table_size)
        index = gov->table_size - 1u;

    return gov->target_lut[index];
}

static const struct power_cal_point builtin_power_points[] = {
    {  500000u,     0u,   548u },
    {  500000u,  2500u,   931u },
    {  500000u,  5000u,  1144u },
    {  500000u,  7500u,  1355u },
    {  500000u, 10000u,  1572u },
    {  600000u,     0u,   704u },
    {  600000u,  2500u,  1000u },
    {  600000u,  5000u,  1285u },
    {  600000u,  7500u,  1582u },
    {  600000u, 10000u,  1874u },
    {  700000u,     0u,   654u },
    {  700000u,  2500u,   973u },
    {  700000u,  5000u,  1332u },
    {  700000u,  7500u,  1651u },
    {  700000u, 10000u,  2003u },
    {  800000u,     0u,   653u },
    {  800000u,  2500u,  1013u },
    {  800000u,  5000u,  1417u },
    {  800000u,  7500u,  1792u },
    {  800000u, 10000u,  2157u },
    {  900000u,     0u,   644u },
    {  900000u,  2500u,  1070u },
    {  900000u,  5000u,  1460u },
    {  900000u,  7500u,  1882u },
    {  900000u, 10000u,  2268u },
    { 1000000u,     0u,   663u },
    { 1000000u,  2500u,  1108u },
    { 1000000u,  5000u,  1561u },
    { 1000000u,  7500u,  1990u },
    { 1000000u, 10000u,  2376u },
    { 1100000u,     0u,   680u },
    { 1100000u,  2500u,  1139u },
    { 1100000u,  5000u,  1618u },
    { 1100000u,  7500u,  2099u },
    { 1100000u, 10000u,  2564u },
    { 1200000u,     0u,   698u },
    { 1200000u,  2500u,  1195u },
    { 1200000u,  5000u,  1684u },
    { 1200000u,  7500u,  2196u },
    { 1200000u, 10000u,  2720u },
    { 1300000u,     0u,   716u },
    { 1300000u,  2500u,  1225u },
    { 1300000u,  5000u,  1742u },
    { 1300000u,  7500u,  2238u },
    { 1300000u, 10000u,  2777u },
    { 1400000u,     0u,   728u },
    { 1400000u,  2500u,  1286u },
    { 1400000u,  5000u,  1868u },
    { 1400000u,  7500u,  2409u },
    { 1400000u, 10000u,  2931u },
    { 1500000u,     0u,   802u },
    { 1500000u,  2500u,  1324u },
    { 1500000u,  5000u,  1878u },
    { 1500000u,  7500u,  2488u },
    { 1500000u, 10000u,  3047u },
    { 1600000u,     0u,   781u },
    { 1600000u,  2500u,  1396u },
    { 1600000u,  5000u,  2021u },
    { 1600000u,  7500u,  2664u },
    { 1600000u, 10000u,  3288u },
    { 1700000u,     0u,   800u },
    { 1700000u,  2500u,  1447u },
    { 1700000u,  5000u,  2103u },
    { 1700000u,  7500u,  2762u },
    { 1700000u, 10000u,  3378u },
    { 1800000u,     0u,   826u },
    { 1800000u,  2500u,  1480u },
    { 1800000u,  5000u,  2158u },
    { 1800000u,  7500u,  2862u },
    { 1800000u, 10000u,  3547u },
    { 1900000u,     0u,   864u },
    { 1900000u,  2500u,  1585u },
    { 1900000u,  5000u,  2279u },
    { 1900000u,  7500u,  3028u },
    { 1900000u, 10000u,  3800u },
    { 2000000u,     0u,   922u },
    { 2000000u,  2500u,  1680u },
    { 2000000u,  5000u,  2436u },
    { 2000000u,  7500u,  3168u },
    { 2000000u, 10000u,  3991u },
    { 2100000u,     0u,   944u },
    { 2100000u,  2500u,  1750u },
    { 2100000u,  5000u,  2547u },
    { 2100000u,  7500u,  3403u },
    { 2100000u, 10000u,  4145u },
    { 2200000u,     0u,  1014u },
    { 2200000u,  2500u,  1889u },
    { 2200000u,  5000u,  2747u },
    { 2200000u,  7500u,  3619u },
    { 2200000u, 10000u,  4534u },
    { 2300000u,     0u,  1062u },
    { 2300000u,  2500u,  2032u },
    { 2300000u,  5000u,  2871u },
    { 2300000u,  7500u,  3817u },
    { 2300000u, 10000u,  4865u },
    { 2400000u,     0u,  1115u },
    { 2400000u,  2500u,  2082u },
    { 2400000u,  5000u,  3069u },
    { 2400000u,  7500u,  4038u },
    { 2400000u, 10000u,  5051u },
    { 2500000u,     0u,  1152u },
    { 2500000u,  2500u,  2160u },
    { 2500000u,  5000u,  3255u },
    { 2500000u,  7500u,  4308u },
    { 2500000u, 10000u,  5215u },
    { 2600000u,     0u,  1258u },
    { 2600000u,  2500u,  2329u },
    { 2600000u,  5000u,  3448u },
    { 2600000u,  7500u,  4559u },
    { 2600000u, 10000u,  5627u },
    { 2700000u,     0u,  1314u },
    { 2700000u,  2500u,  2423u },
    { 2700000u,  5000u,  3584u },
    { 2700000u,  7500u,  4717u },
    { 2700000u, 10000u,  6013u },
    { 2800000u,     0u,  1369u },
    { 2800000u,  2500u,  2551u },
    { 2800000u,  5000u,  3807u },
    { 2800000u,  7500u,  5063u },
    { 2800000u, 10000u,  6323u },
    { 2900000u,     0u,  1427u },
    { 2900000u,  2500u,  2717u },
    { 2900000u,  5000u,  4013u },
    { 2900000u,  7500u,  5374u },
    { 2900000u, 10000u,  6712u },
    { 3000000u,     0u,  1459u },
    { 3000000u,  2500u,  2882u },
    { 3000000u,  5000u,  4145u },
    { 3000000u,  7500u,  5506u },
    { 3000000u, 10000u,  7131u },
    { 3100000u,     0u,  1540u },
    { 3100000u,  2500u,  3014u },
    { 3100000u,  5000u,  4488u },
    { 3100000u,  7500u,  5988u },
    { 3100000u, 10000u,  7517u },
    { 3200000u,     0u,  1612u },
    { 3200000u,  2500u,  3220u },
    { 3200000u,  5000u,  4694u },
    { 3200000u,  7500u,  6294u },
    { 3200000u, 10000u,  7898u },
    { 3300000u,     0u,  1718u },
    { 3300000u,  2500u,  3439u },
    { 3300000u,  5000u,  5060u },
    { 3300000u,  7500u,  6833u },
    { 3300000u, 10000u,  8357u },
    { 3400000u,     0u,  1711u },
    { 3400000u,  2500u,  3465u },
    { 3400000u,  5000u,  5288u },
    { 3400000u,  7500u,  6970u },
    { 3400000u, 10000u,  8770u },
    { 3500000u,     0u,  1711u },
    { 3500000u,  2500u,  3465u },
    { 3500000u,  5000u,  5288u },
    { 3500000u,  7500u,  6970u },
    { 3500000u, 10000u,  8770u },
};

_Static_assert(POWER_FREQ_MIN_KHZ
               + (POWER_FREQ_COUNT - 1u) * POWER_FREQ_STEP_KHZ
               == POWER_FREQ_MAX_KHZ,
               "power table range mismatch");

static int compare_power_cal(const void *a, const void *b)
{
    const struct power_cal_point *pa = a;
    const struct power_cal_point *pb = b;

    if (pa->freq_khz < pb->freq_khz)
        return -1;
    if (pa->freq_khz > pb->freq_khz)
        return 1;
    if (pa->usage_bp < pb->usage_bp)
        return -1;
    if (pa->usage_bp > pb->usage_bp)
        return 1;
    return 0;
}

static int load_power_cal(const char *path, struct power_cal_point *points,
                          size_t max, size_t *count_out)
{
    FILE *fp;
    char line[256];
    size_t count = 0;

    fp = fopen(path, "r");
    if (fp == NULL)
        return -1;

    while (fgets(line, sizeof(line), fp) != NULL) {
        char *p = line;
        double freq_mhz;
        double usage_pct;
        double power_mw;
        int workers;
        int fields;

        while (*p == ' ' || *p == '\t')
            p++;
        if (*p == '\0' || *p == '\n' || *p == '#')
            continue;

        fields = sscanf(p, "%lf,%d,%lf,%lf",
                        &freq_mhz, &workers, &usage_pct, &power_mw);
        if (fields != 4) {
            fields = sscanf(p, "%lf,%lf,%lf",
                            &freq_mhz, &usage_pct, &power_mw);
            if (fields != 3)
                continue;
        }

        if (freq_mhz < 100.0 || freq_mhz > 5000.0 ||
            usage_pct < 0.0 || usage_pct > 100.0 ||
            power_mw < 0.0 || power_mw > 65535.0)
            continue;

        points[count].freq_khz = (uint32_t)(freq_mhz * 1000.0 + 0.5);
        points[count].usage_bp = (uint32_t)(usage_pct * 100.0 + 0.5);
        points[count].power_mw = (uint16_t)(power_mw + 0.5);
        count++;
        if (count >= max)
            break;
    }

    fclose(fp);

    if (count < 2)
        return -1;

    qsort(points, count, sizeof(points[0]), compare_power_cal);
    *count_out = count;
    return 0;
}

static uint32_t cal_curve_power(const struct power_cal_point *points,
                                size_t count, uint32_t freq_khz,
                                uint32_t usage_bp)
{
    uint32_t u0 = 0, u1 = 0, p0 = 0, p1 = 0;
    bool have0 = false, have1 = false;
    size_t i;

    for (i = 0; i < count; i++) {
        if (points[i].freq_khz != freq_khz)
            continue;
        if (points[i].usage_bp <= usage_bp &&
            (!have0 || points[i].usage_bp > u0)) {
            u0 = points[i].usage_bp;
            p0 = points[i].power_mw;
            have0 = true;
        }
        if (points[i].usage_bp >= usage_bp &&
            (!have1 || points[i].usage_bp < u1)) {
            u1 = points[i].usage_bp;
            p1 = points[i].power_mw;
            have1 = true;
        }
    }

    if (!have0) {
        bool found = false;

        for (i = 0; i < count; i++) {
            if (points[i].freq_khz != freq_khz)
                continue;
            if (!found || points[i].usage_bp < u0) {
                u0 = points[i].usage_bp;
                p0 = points[i].power_mw;
                found = true;
            }
        }
        have0 = found;
    }
    if (!have1) {
        bool found = false;

        for (i = 0; i < count; i++) {
            if (points[i].freq_khz != freq_khz)
                continue;
            if (!found || points[i].usage_bp > u1) {
                u1 = points[i].usage_bp;
                p1 = points[i].power_mw;
                found = true;
            }
        }
        have1 = found;
    }

    if (!have0 || !have1)
        return 0;
    if (u1 == u0)
        return p0;

    {
        int64_t num = (int64_t)(usage_bp - u0) * ((int64_t)p1 - (int64_t)p0);
        int64_t value = (int64_t)p0 + num / (int64_t)(u1 - u0);

        if (value < 0)
            value = 0;
        if (value > 65535)
            value = 65535;
        return (uint32_t)value;
    }
}

static void build_power_lut_cal(struct governor *gov,
                                const struct power_cal_point *points,
                                size_t count)
{
    size_t i;
    size_t j;

    for (i = 0; i < POWER_FREQ_COUNT; i++) {
        uint32_t freq_khz = POWER_FREQ_MIN_KHZ
                          + (uint32_t)i * POWER_FREQ_STEP_KHZ;
        uint32_t f0 = 0, f1 = 0;
        bool have0 = false, have1 = false;

        for (j = 0; j < count; j++) {
            if (points[j].freq_khz <= freq_khz &&
                (!have0 || points[j].freq_khz > f0)) {
                f0 = points[j].freq_khz;
                have0 = true;
            }
            if (points[j].freq_khz >= freq_khz &&
                (!have1 || points[j].freq_khz < f1)) {
                f1 = points[j].freq_khz;
                have1 = true;
            }
        }

        if (!have0 && !have1)
            return;
        if (!have0)
            f0 = f1;
        if (!have1)
            f1 = f0;

        for (j = 0; j < POWER_BUCKETS; j++) {
            uint32_t usage_bp = (uint32_t)j * 100u;
            uint32_t p0 = cal_curve_power(points, count, f0, usage_bp);
            uint32_t p1 = cal_curve_power(points, count, f1, usage_bp);
            int64_t power_mw;

            if (f1 == f0) {
                power_mw = p0;
            } else {
                int64_t num = (int64_t)(freq_khz - f0)
                            * ((int64_t)p1 - (int64_t)p0);
                power_mw = (int64_t)p0 + num / (int64_t)(f1 - f0);
            }

            if (power_mw < 0)
                power_mw = 0;
            if (power_mw > 65535)
                power_mw = 65535;
            gov->power_lut[i][j] = (uint16_t)power_mw;
        }
    }
}

static void build_power_lut(struct governor *gov)
{
    struct power_cal_point points[POWER_CAL_MAX];
    size_t count = 0;

    if (load_power_cal(POWER_CAL_PATH, points, POWER_CAL_MAX, &count) == 0) {
        build_power_lut_cal(gov, points, count);
        if (gov->verbose)
            printf("power calibration: %s (%zu points)\n",
                   POWER_CAL_PATH, count);
    } else {
        size_t builtin_count = sizeof(builtin_power_points)
                             / sizeof(builtin_power_points[0]);

        build_power_lut_cal(gov, builtin_power_points, builtin_count);
        if (gov->verbose)
            printf("power calibration: built-in (%zu points)\n",
                   builtin_count);
    }
}

static void governor_close(struct governor *gov)
{
    if (gov->stat_fd >= 0) {
        close(gov->stat_fd);
        gov->stat_fd = -1;
    }
    if (gov->max_fd >= 0) {
        close(gov->max_fd);
        gov->max_fd = -1;
    }
    if (gov->cur_freq_fd >= 0) {
        close(gov->cur_freq_fd);
        gov->cur_freq_fd = -1;
    }
}

static int open_uv_alarm(void)
{
    DIR *dir;
    struct dirent *entry;
    int fd = -1;

    dir = opendir("/sys/class/hwmon");
    if (dir == NULL)
        return -1;

    while ((entry = readdir(dir)) != NULL) {
        char name_path[PATH_BUF_SIZE];
        char alarm_path[PATH_BUF_SIZE];
        char name[64];
        ssize_t len;
        int nfd;

        if (entry->d_name[0] == '.')
            continue;
        snprintf(name_path, sizeof(name_path), "/sys/class/hwmon/%s/name",
                 entry->d_name);
        nfd = open(name_path, O_RDONLY);
        if (nfd < 0)
            continue;
        len = read(nfd, name, sizeof(name) - 1u);
        close(nfd);
        if (len <= 0)
            continue;
        name[len] = '\0';
        name[strcspn(name, "\n")] = '\0';
        if (strcmp(name, "rpi_volt") != 0)
            continue;
        snprintf(alarm_path, sizeof(alarm_path),
                 "/sys/class/hwmon/%s/in0_lcrit_alarm", entry->d_name);
        fd = open(alarm_path, O_RDONLY);
        break;
    }

    closedir(dir);
    return fd;
}

static int read_uv_alarm(const struct governor *gov)
{
    char buf[8];
    ssize_t len;

    if (gov->uv_fd < 0)
        return 0;
    if (lseek(gov->uv_fd, 0, SEEK_SET) < 0)
        return 0;
    len = read(gov->uv_fd, buf, sizeof(buf) - 1u);
    if (len <= 0)
        return 0;
    buf[len] = '\0';
    return atoi(buf) != 0;
}

static int governor_init(struct governor *gov, const char *policy_dir,
                         unsigned int steps, unsigned int freq_step_mhz,
                         uint64_t sample_ns, uint32_t power_limit_mw,
                         unsigned int power_sample_hz,
                         bool dry_run, bool verbose,
                         unsigned int dwell_mult, unsigned int uv_steps,
                         const char *governor)
{
    char path[PATH_BUF_SIZE];
    uint32_t cpuinfo_min_khz;
    uint32_t cpuinfo_max_khz;
    uint32_t full_load_cap_khz;
    uint32_t available_khz[MAX_FREQS];
    size_t available_count;

    memset(gov, 0, sizeof(*gov));
    gov->stat_fd = -1;
    gov->max_fd = -1;
    gov->cur_freq_fd = -1;
    gov->power_limit_mw = power_limit_mw;
    gov->power_sample_hz = power_sample_hz;
    gov->power_sample_ns = power_sample_hz > 0
                           ? 1000000000ull / power_sample_hz : 0;
    gov->next_power_sample_ns = 0;
    gov->measured_power_valid = false;
    gov->steps = steps;
    gov->knee_percent = 100u - steps * REDUCTION_STEP_PERCENT;
    gov->freq_step_khz = freq_step_mhz * 1000u;
    gov->max_reduction_khz = steps * gov->freq_step_khz;
    gov->table_size = (size_t)steps + 1u;
    gov->sample_ns = sample_ns;
    gov->dwell_mult = dwell_mult;
    gov->dwell_ns = sample_ns * (uint64_t)dwell_mult;
    gov->uv_steps = uv_steps;
    gov->uv_fd = uv_steps > 0 ? open_uv_alarm() : -1;
    if (uv_steps > 0 && gov->uv_fd < 0 && verbose)
        fprintf(stderr,
                "rpi-max-boost: --uv-backoff: rpi_volt alarm not found\n");
    gov->dry_run = dry_run;
    gov->verbose = verbose;

    if (join_path(path, sizeof(path), policy_dir, "cpuinfo_min_freq") < 0 ||
        read_u32_file(path, &cpuinfo_min_khz) < 0) {
        fprintf(stderr, "rpi-max-boost: cannot read %s/cpuinfo_min_freq: %s\n",
                policy_dir, strerror(errno));
        return -1;
    }

    if (join_path(path, sizeof(path), policy_dir, "cpuinfo_max_freq") < 0 ||
        read_u32_file(path, &cpuinfo_max_khz) < 0) {
        fprintf(stderr, "rpi-max-boost: cannot read %s/cpuinfo_max_freq: %s\n",
                policy_dir, strerror(errno));
        return -1;
    }

    if (!dry_run) {
        if (join_path(path, sizeof(path), policy_dir, "scaling_min_freq") < 0 ||
            write_u32_file(path, STARTUP_MIN_FREQ_KHZ) < 0) {
            fprintf(stderr,
                    "rpi-max-boost: cannot set scaling_min_freq=%u: %s\n",
                    STARTUP_MIN_FREQ_KHZ, strerror(errno));
        }
    } else if (verbose) {
        printf("would set scaling_min_freq=%u kHz\n", STARTUP_MIN_FREQ_KHZ);
    }

    if (join_path(path, sizeof(path), policy_dir, "scaling_min_freq") < 0 ||
        read_u32_file(path, &gov->scaling_min_khz) < 0) {
        fprintf(stderr, "rpi-max-boost: cannot read %s/scaling_min_freq: %s\n",
                policy_dir, strerror(errno));
        return -1;
    }

    if (join_path(path, sizeof(path), policy_dir, "scaling_max_freq") < 0 ||
        read_u32_file(path, &gov->initial_max_khz) < 0) {
        fprintf(stderr, "rpi-max-boost: cannot read %s/scaling_max_freq: %s\n",
                policy_dir, strerror(errno));
        return -1;
    }

    if (join_path(path, sizeof(path), policy_dir,
                  "scaling_available_frequencies") < 0 ||
        read_frequencies(path, available_khz, MAX_FREQS,
                         &available_count) < 0) {
        fprintf(stderr,
                "rpi-max-boost: cannot read %s/scaling_available_frequencies: %s\n",
                policy_dir, strerror(errno));
        return -1;
    }

    if (cpuinfo_min_khz > cpuinfo_max_khz ||
        gov->scaling_min_khz > cpuinfo_max_khz ||
        gov->initial_max_khz < gov->scaling_min_khz ||
        gov->initial_max_khz > cpuinfo_max_khz) {
        fprintf(stderr, "rpi-max-boost: invalid cpufreq limits in %s\n",
                policy_dir);
        return -1;
    }

    gov->uncapped_khz = cpuinfo_max_khz;
    gov->power_target_khz = gov->uncapped_khz;
    full_load_cap_khz = cpuinfo_max_khz > gov->max_reduction_khz
                        ? cpuinfo_max_khz - gov->max_reduction_khz
                        : 0;

    if (full_load_cap_khz < gov->scaling_min_khz)
        full_load_cap_khz = gov->scaling_min_khz;
    if (full_load_cap_khz > gov->uncapped_khz)
        full_load_cap_khz = gov->uncapped_khz;

    gov->full_load_cap_khz = full_load_cap_khz;
    gov->last_written_khz = gov->initial_max_khz;

    sort_frequencies(available_khz, available_count);
    gov->opp_count = available_count;
    memcpy(gov->opps, available_khz,
           available_count * sizeof(gov->opps[0]));
    build_target_lut(gov, available_khz, available_count);
    build_power_lut(gov);

    gov->stat_fd = open("/proc/stat", O_RDONLY | O_CLOEXEC);
    if (gov->stat_fd < 0) {
        fprintf(stderr, "rpi-max-boost: cannot open /proc/stat: %s\n",
                strerror(errno));
        governor_close(gov);
        return -1;
    }

    if (!gov->dry_run) {
        if (join_path(path, sizeof(path), policy_dir, "scaling_max_freq") < 0) {
            governor_close(gov);
            return -1;
        }

        gov->max_fd = open(path, O_WRONLY | O_CLOEXEC);
        if (gov->max_fd < 0) {
            fprintf(stderr,
                    "rpi-max-boost: cannot open %s for writing: %s\n",
                    path, strerror(errno));
            governor_close(gov);
            return -1;
        }
    }

    if (gov->power_limit_mw > 0) {
        if (join_path(path, sizeof(path), policy_dir, "scaling_cur_freq") < 0 ||
            (gov->cur_freq_fd = open(path, O_RDONLY | O_CLOEXEC)) < 0) {
            fprintf(stderr,
                    "rpi-max-boost: cannot open %s: %s\n",
                    path, strerror(errno));
            governor_close(gov);
            return -1;
        }
    }

    (void)configure_governor(policy_dir, governor, sample_ns, dry_run,
                            verbose);

    if (gov->verbose) {
        size_t i;

        printf("policy: %s\n", policy_dir);
        printf("cpuinfo: min=%" PRIu32 " kHz max=%" PRIu32 " kHz\n",
               cpuinfo_min_khz, gov->uncapped_khz);
        printf("scaling: min=%" PRIu32 " kHz initial_max=%" PRIu32 " kHz\n",
               gov->scaling_min_khz, gov->initial_max_khz);
        printf("uncapped=%" PRIu32 " full_load_cap=%" PRIu32
               " reduction_range=%" PRIu32 " kHz\n",
               gov->uncapped_khz, gov->full_load_cap_khz,
               gov->uncapped_khz - gov->full_load_cap_khz);
        printf("reduction_steps=%u knee=%u%% freq_step=%" PRIu32
               " kHz max_reduction=%" PRIu32 " kHz\n",
               gov->steps, gov->knee_percent, gov->freq_step_khz,
               gov->max_reduction_khz);
        printf("step table:\n");
        for (i = 0; i < gov->table_size; i++) {
            uint32_t low = i == 0
                           ? 0
                           : gov->knee_percent
                             + (uint32_t)(i - 1u) * REDUCTION_STEP_PERCENT;
            uint32_t high = gov->knee_percent
                          + (uint32_t)i * REDUCTION_STEP_PERCENT;
            uint32_t reduction = (uint32_t)i * gov->freq_step_khz;

            if (high > 100u)
                high = 100u;

            printf("  step %" PRIu32 ": load %" PRIu32 "-%" PRIu32
                   "%% reduction=%" PRIu32 " target=%" PRIu32 " kHz\n",
                   (uint32_t)i, low, high, reduction,
                   gov->target_lut[i]);
        }
        printf("sample interval: %llu ms\n",
               (unsigned long long)(gov->sample_ns / NS_PER_MS));
        printf("write dwell: %llu ms (dwell-mult %u)\n",
               (unsigned long long)(gov->dwell_ns / NS_PER_MS),
               gov->dwell_mult);
        if (gov->power_limit_mw > 0) {
            printf("power limit: %u mW\n", gov->power_limit_mw);
            printf("power target: %u kHz\n", gov->power_target_khz);
        } else {
            printf("power limit: disabled\n");
        }
        if (gov->power_sample_hz > 0) {
            printf("power sample: %u Hz (%s)\n", gov->power_sample_hz,
                   gov->power_limit_mw > 0 ? "PMIC VDD_CORE"
                                           : "inactive: no power limit");
        } else {
            printf("power sample: disabled (lookup table)\n");
        }
        if (gov->uv_steps > 0) {
            printf("uv backoff: %u step(s)/s (step %u kHz, hold %u ms)\n",
                   gov->uv_steps, gov->freq_step_khz,
                   (unsigned int)UV_STEP_MS);
        }
        fflush(stdout);
    }

    return 0;
}

static void log_loop_error(const char *what)
{
    static time_t last_log;

    time_t now = time(NULL);

    if (now != last_log) {
        last_log = now;
        fprintf(stderr, "rpi-max-boost: %s: %s\n", what, strerror(errno));
    }
}

static int install_signal_handlers(void)
{
    struct sigaction sa;

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = handle_stop_signal;
    sigemptyset(&sa.sa_mask);

    if (sigaction(SIGTERM, &sa, NULL) < 0 ||
        sigaction(SIGINT, &sa, NULL) < 0 ||
        sigaction(SIGHUP, &sa, NULL) < 0) {
        return -1;
    }
    return 0;
}

static void add_sample_interval(struct timespec *next, uint64_t interval_ns)
{
    next->tv_sec += (time_t)(interval_ns / 1000000000ull);
    next->tv_nsec += (long)(interval_ns % 1000000000ull);
    while (next->tv_nsec >= 1000000000L) {
        next->tv_sec++;
        next->tv_nsec -= 1000000000L;
    }
}

static uint64_t timespec_to_ns(const struct timespec *ts)
{
    return (uint64_t)ts->tv_sec * 1000000000ull
         + (uint64_t)ts->tv_nsec;
}


static void sleep_ms(unsigned int ms)
{
    struct timespec ts;

    ts.tv_sec = (time_t)(ms / 1000u);
    ts.tv_nsec = (long)(ms % 1000u) * 1000000L;
    while (nanosleep(&ts, &ts) < 0 && errno == EINTR)
        ;
}

static bool is_old_process_name(const char *comm)
{
    return strcmp(comm, OLD_PROC_NAME) == 0
        || strcmp(comm, NEW_PROC_NAME) == 0;
}

static void kill_old_instances(void)
{
    DIR *dir;
    struct dirent *entry;
    pid_t pids[64];
    size_t count = 0;
    size_t i;
    pid_t self = getpid();

    dir = opendir("/proc");
    if (dir == NULL)
        return;

    while ((entry = readdir(dir)) != NULL && count < 64u) {
        char path[64];
        char comm[64];
        char *end;
        long pid;
        ssize_t len;
        int fd;

        pid = strtol(entry->d_name, &end, 10);
        if (*end != '\0' || pid <= 0 || (pid_t)pid == self)
            continue;

        snprintf(path, sizeof(path), "/proc/%ld/comm", pid);
        fd = open(path, O_RDONLY);
        if (fd < 0)
            continue;
        len = read(fd, comm, sizeof(comm) - 1u);
        close(fd);
        if (len <= 0)
            continue;
        comm[len] = '\0';
        comm[strcspn(comm, "\n")] = '\0';

        if (is_old_process_name(comm))
            pids[count++] = (pid_t)pid;
    }
    closedir(dir);

    for (i = 0; i < count; i++)
        (void)kill(pids[i], SIGTERM);

    for (int round = 0; round < 20 && count > 0; round++) {
        bool alive = false;

        for (i = 0; i < count; i++) {
            if (kill(pids[i], 0) == 0)
                alive = true;
        }
        if (!alive)
            break;
        sleep_ms(100u);
    }

    for (i = 0; i < count; i++)
        (void)kill(pids[i], SIGKILL);
}

static int daemonize(const char *log_path)
{
    pid_t pid;
    int fd;

    pid = fork();
    if (pid < 0)
        return -1;
    if (pid > 0)
        _exit(0);

    if (setsid() < 0)
        return -1;

    pid = fork();
    if (pid < 0)
        return -1;
    if (pid > 0)
        _exit(0);

    if (chdir("/") < 0)
        return -1;

    fd = open("/dev/null", O_RDONLY);
    if (fd >= 0) {
        (void)dup2(fd, STDIN_FILENO);
        if (fd > STDERR_FILENO)
            close(fd);
    }

    fd = open(log_path, O_WRONLY | O_CREAT | O_APPEND, 0644);
    if (fd >= 0) {
        (void)dup2(fd, STDOUT_FILENO);
        (void)dup2(fd, STDERR_FILENO);
        if (fd > STDERR_FILENO)
            close(fd);
    }

    return 0;
}

static void write_pid_file(void)
{
    char buf[32];
    int fd;
    int len;

    fd = open(PID_PATH, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0)
        return;
    len = snprintf(buf, sizeof(buf), "%ld\n", (long)getpid());
    if (len > 0)
        (void)write(fd, buf, (size_t)len);
    close(fd);
}

int main(int argc, char **argv)
{
    const char *policy_dir = DEFAULT_POLICY_DIR;
    const char *governor = "conservative";
    unsigned int steps = REDUCTION_STEPS;
    unsigned int freq_step_mhz = DEFAULT_FREQ_STEP_MHZ;
    uint64_t sample_ns = (uint64_t)DEFAULT_SAMPLE_MS * NS_PER_MS;
    uint32_t power_limit_mw = DEFAULT_POWER_LIMIT_MW;
    unsigned int power_sample_hz = DEFAULT_POWER_SAMPLE_HZ;
    bool dry_run = false;
    bool verbose = false;
    bool foreground = false;
    unsigned int dwell_mult = DEFAULT_DWELL_MULT;
    unsigned int uv_steps = 0;
    struct governor gov;
    struct cpu_sample previous;
    struct timespec next;
    int parse_rc;
    int rc;

    parse_rc = parse_options(argc, argv, &policy_dir, &steps, &freq_step_mhz,
                             &sample_ns, &power_limit_mw, &power_sample_hz,
                             &dry_run, &verbose, &foreground, &dwell_mult,
                             &uv_steps, &governor);
    if (parse_rc > 0)
        return 0;
    if (parse_rc < 0)
        return 2;

    if (!dry_run && geteuid() != 0) {
        fprintf(stderr,
                "rpi-max-boost: must run as root (or use --dry-run)\n");
        return 1;
    }

    if (!dry_run) {
        kill_old_instances();
        if (!foreground && daemonize(LOG_PATH) < 0) {
            fprintf(stderr, "rpi-max-boost: cannot daemonize: %s\n",
                    strerror(errno));
            return 1;
        }
        write_pid_file();
    }

    if (governor_init(&gov, policy_dir, steps, freq_step_mhz, sample_ns,
                      power_limit_mw, power_sample_hz, dry_run, verbose,
                      dwell_mult, uv_steps, governor) < 0)
        return 1;

    if (install_signal_handlers() < 0) {
        fprintf(stderr, "rpi-max-boost: cannot install signal handlers: %s\n",
                strerror(errno));
        governor_close(&gov);
        return 1;
    }

    (void)prctl(PR_SET_NAME, "rpi-max-boost", 0, 0, 0);

    if (read_cpu_sample(gov.stat_fd, &previous) < 0) {
        fprintf(stderr, "rpi-max-boost: cannot read initial /proc/stat: %s\n",
                strerror(errno));
        governor_close(&gov);
        return 1;
    }

    if (clock_gettime(CLOCK_MONOTONIC, &next) < 0) {
        fprintf(stderr, "rpi-max-boost: clock_gettime failed: %s\n",
                strerror(errno));
        governor_close(&gov);
        return 1;
    }

    while (!stop_requested) {
        struct cpu_sample current;
        uint64_t usage_bp;
        uint32_t desired_khz;
        uint32_t write_khz;

        add_sample_interval(&next, gov.sample_ns);
        do {
            rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        } while (rc == EINTR && !stop_requested);

        if (rc != 0 && rc != EINTR) {
            fprintf(stderr, "rpi-max-boost: clock_nanosleep failed: %s\n",
                    strerror(rc));
            break;
        }
        if (stop_requested)
            break;

        if (read_cpu_sample(gov.stat_fd, &current) < 0) {
            log_loop_error("cannot read /proc/stat");
            continue;
        }

        if (!usage_basis_points(&previous, &current, &usage_bp)) {
            previous = current;
            continue;
        }

        desired_khz = target_frequency_khz(&gov, usage_bp);

        if (gov.uv_steps > 0) {
            uint64_t now_ns = timespec_to_ns(&next);
            int uv = read_uv_alarm(&gov);
            uint32_t old_cap = gov.uv_cap_khz;

            if (uv) {
                if (gov.uv_cap_khz == 0)
                    gov.uv_cap_khz = gov.last_written_khz != 0
                                   ? gov.last_written_khz
                                   : gov.initial_max_khz;
                if (now_ns >= gov.uv_next_drop_ns) {
                    uint64_t delta = (uint64_t)gov.freq_step_khz
                                   * gov.uv_steps;

                    if (gov.uv_cap_khz > gov.scaling_min_khz) {
                        if (delta >= (uint64_t)(gov.uv_cap_khz
                                                - gov.scaling_min_khz))
                            gov.uv_cap_khz = gov.scaling_min_khz;
                        else
                            gov.uv_cap_khz -= (uint32_t)delta;
                    }
                    gov.uv_next_drop_ns = now_ns
                        + (uint64_t)UV_STEP_MS * NS_PER_MS;
                }
                gov.uv_hold_until_ns = now_ns
                    + (uint64_t)UV_STEP_MS * NS_PER_MS;
            } else if (gov.uv_cap_khz != 0 &&
                       now_ns >= gov.uv_hold_until_ns) {
                gov.uv_cap_khz = 0;
            }

            if (gov.uv_cap_khz != 0 && desired_khz > gov.uv_cap_khz)
                desired_khz = gov.uv_cap_khz;
            if (gov.verbose && gov.uv_cap_khz != old_cap) {
                if (gov.uv_cap_khz != 0)
                    printf("uv=1 cap=%u kHz\n", gov.uv_cap_khz);
                else
                    printf("uv=0 cap released\n");
            }
        }

        if (gov.power_limit_mw > 0 && gov.power_sample_hz > 0) {
            uint64_t now_ns = timespec_to_ns(&next);

            if (gov.next_power_sample_ns == 0 ||
                now_ns >= gov.next_power_sample_ns) {
                uint32_t measured_mw = read_core_power_mw();

                if (measured_mw > 0) {
                    gov.measured_power_mw = measured_mw;
                    gov.measured_power_valid = true;
                    if (gov.verbose)
                        printf("power=%u mW (pmic)\n", measured_mw);
                } else {
                    gov.measured_power_valid = false;
                    if (gov.verbose)
                        printf("power sample failed; using lookup table\n");
                }
                gov.next_power_sample_ns = now_ns + gov.power_sample_ns;
            }
        }

        if (gov.power_limit_mw > 0) {
            uint32_t power_mw = 0;
            bool have_power = false;

            if (gov.power_sample_hz > 0 && gov.measured_power_valid) {
                power_mw = gov.measured_power_mw;
                have_power = true;
            } else if (gov.cur_freq_fd >= 0) {
                uint32_t cur_khz;

                if (read_u32_fd(gov.cur_freq_fd, &cur_khz) == 0) {
                    uint32_t row;
                    uint32_t bucket;

                    if (cur_khz < POWER_FREQ_MIN_KHZ)
                        row = 0;
                    else
                        row = (cur_khz - POWER_FREQ_MIN_KHZ)
                            / POWER_FREQ_STEP_KHZ;
                    if (row >= POWER_FREQ_COUNT)
                        row = POWER_FREQ_COUNT - 1u;

                    bucket = (uint32_t)(usage_bp / 100u);
                    if (bucket >= POWER_BUCKETS)
                        bucket = POWER_BUCKETS - 1u;

                    power_mw = gov.power_lut[row][bucket];
                    have_power = true;
                }
            }

            if (have_power) {
                uint32_t hysteresis_mw =
                    gov.power_limit_mw / POWER_HYSTERESIS_DIV;

                if (power_mw > gov.power_limit_mw + hysteresis_mw) {
                    if (gov.power_target_khz > gov.scaling_min_khz) {
                        gov.power_target_khz -= gov.freq_step_khz;
                        if (gov.power_target_khz < gov.scaling_min_khz)
                            gov.power_target_khz = gov.scaling_min_khz;
                    }
                    gov.low_power_count = 0;
                } else if (power_mw + hysteresis_mw < gov.power_limit_mw) {
                    if (++gov.low_power_count >= POWER_LOW_CONFIRM) {
                        if (gov.power_target_khz < gov.uncapped_khz) {
                            gov.power_target_khz += gov.freq_step_khz;
                            if (gov.power_target_khz > gov.uncapped_khz)
                                gov.power_target_khz = gov.uncapped_khz;
                        }
                        gov.low_power_count = 0;
                    }
                } else {
                    gov.low_power_count = 0;
                }

                if (gov.power_target_khz < desired_khz)
                    desired_khz = gov.power_target_khz;
            }
        }

        if (desired_khz != gov.last_written_khz) {
            uint64_t now_ns = timespec_to_ns(&next);

            if (gov.last_write_ns == 0 ||
                now_ns - gov.last_write_ns >= gov.dwell_ns) {
                write_khz = desired_khz;

                if (desired_khz > gov.last_written_khz) {
                    write_khz = next_opp_above(&gov, gov.last_written_khz,
                                               desired_khz);
                }

                if (gov.dry_run) {
                    if (gov.verbose) {
                        printf("usage=%" PRIu64 ".%02" PRIu64
                               "%% desired=%" PRIu32 " write=%" PRIu32
                               " kHz (dry-run)\n",
                               usage_bp / 100u, usage_bp % 100u,
                               desired_khz, write_khz);
                    }
                    gov.last_written_khz = write_khz;
                    gov.last_write_ns = now_ns;
                } else if (write_u32_fd(gov.max_fd, write_khz) == 0) {
                    gov.last_written_khz = write_khz;
                    gov.last_write_ns = now_ns;
                    if (gov.verbose) {
                        printf("usage=%" PRIu64 ".%02" PRIu64
                               "%% desired=%" PRIu32 " write=%" PRIu32
                               " kHz\n",
                               usage_bp / 100u, usage_bp % 100u,
                               desired_khz, write_khz);
                        fflush(stdout);
                    }
                } else {
                    log_loop_error("cannot write scaling_max_freq");
                }
            }
        }

        previous = current;
    }

    governor_close(&gov);
    if (!dry_run)
        (void)unlink(PID_PATH);
    return 0;
}
