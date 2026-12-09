/*
 * example.c - exercise every libimu function.
 *
 * usage: example [-m read|fresh|median] [-n samples] [-t timeout_ms] [-c loops]
 *
 * Runs self-tests first (argument checks and imu_median), then prints
 * accel and gyro data in the chosen mode until Ctrl+C or -c loops.
 * Exits 1 if any self-test failed.
 */
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "imu.h"

enum mode {
  MODE_READ,
  MODE_FRESH,
  MODE_MEDIAN,
};

static volatile sig_atomic_t running = 1;
static int failures = 0;

static void
on_signal(int sig)
{
  (void)sig;
  running = 0;
}

static void
check(int ok, const char *what)
{
  printf("%s %s\n", ok ? "PASS" : "FAIL", what);
  if (!ok) {
    failures++;
  }
}

static void
usage(void)
{
  fprintf(stderr, "usage: example [-m read|fresh|median] [-n samples]"
      " [-t timeout_ms] [-c loops]\n");
  exit(2);
}

static int
parse_int(const char *s, int min, int max)
{
  char  *end;
  long   v;

  errno = 0;
  v = strtol(s, &end, 10);
  if (errno != 0 || *end != '\0' || v < min || v > max) {
    usage();
  }
  return (int)v;
}

static void
print_sample(const char *label, const struct imu_sample *s)
{
  printf("%-6s %-5s %lld  %9.4f %9.4f %9.4f\n", label,
      s->sensor == IMU_ACCEL ? "accel" : "gyro",
      (long long)s->timestamp_ns, s->x, s->y, s->z);
}

/* imu_median needs no hardware: check it against known values. */
static void
test_median(void)
{
  struct imu_sample  in[4] = {
    { IMU_ACCEL,  3.0,   1.0, 9.0, 10 },
    { IMU_ACCEL,  1.0, 100.0, 9.0, 40 },
    { IMU_ACCEL,  2.0,   2.0, 8.0, 30 },
    { IMU_ACCEL, 50.0,   3.0, 7.0, 20 },
  };
  struct imu_sample  out;
  int    r;

  r = imu_median(in, 3, &out);
  check(r == 0 && out.x == 2.0 && out.y == 2.0 && out.z == 9.0,
      "imu_median odd count");
  check(out.timestamp_ns == 40, "imu_median newest timestamp");

  r = imu_median(in, 4, &out);
  check(r == 0 && out.x == 2.5 && out.y == 2.5 && out.z == 8.5,
      "imu_median even count");
  check(in[0].x == 3.0 && in[3].x == 50.0, "imu_median leaves input intact");

  errno = 0;
  check(imu_median(in, 0, &out) == -1 && errno == EINVAL,
      "imu_median rejects n = 0");
  errno = 0;
  check(imu_median(in, SAMPLE_MAX + 1, &out) == -1 && errno == EINVAL,
      "imu_median rejects n > SAMPLE_MAX");

  in[1].sensor = IMU_GYRO;
  errno = 0;
  check(imu_median(in, 4, &out) == -1 && errno == EINVAL,
      "imu_median rejects mixed sensors");
}

static void
test_args(struct imu *imu)
{
  struct imu_sample  s;
  enum imu_sensor    bad = (enum imu_sensor)2;

  errno = 0;
  check(imu_read(imu, &s, 1, 0, bad) == -1 && errno == EINVAL,
      "imu_read rejects invalid sensor");
  errno = 0;
  check(imu_read_fresh(imu, &s, 1, 0, bad) == -1 && errno == EINVAL,
      "imu_read_fresh rejects invalid sensor");
  errno = 0;
  check(imu_read_fresh(imu, &s, 0, 0, IMU_ACCEL) == -1 && errno == EINVAL,
      "imu_read_fresh rejects max = 0");
  check(imu_fd(imu, IMU_ACCEL) >= 0 && imu_fd(imu, IMU_GYRO) >= 0 &&
      imu_fd(imu, IMU_ACCEL) != imu_fd(imu, IMU_GYRO),
      "imu_fd gives two distinct descriptors");
}

/* One read of one sensor in the chosen mode. Returns -1 to stop. */
static int
run_sensor(struct imu *imu, enum imu_sensor sensor, enum mode mode,
    int samples, int timeout_ms)
{
  struct imu_sample  s[SAMPLE_MAX], med;
  int    i, n;

  if (mode == MODE_READ) {
    n = imu_read(imu, s, samples, timeout_ms, sensor);
  } else {
    n = imu_read_fresh(imu, s, samples, timeout_ms, sensor);
  }
  if (n < 0) {
    if (errno == EINTR) {
      return 0;
    }
    fprintf(stderr, "read: %s\n", strerror(errno));
    return -1;
  }
  if (n > samples) {
    check(0, "read returned more samples than requested");
  }
  for (i = 0; i < n; i++) {
    if (s[i].sensor != sensor) {
      check(0, "read returned a sample from the other sensor");
    }
    if (mode != MODE_MEDIAN) {
      print_sample(mode == MODE_READ ? "read" : "fresh", &s[i]);
    }
  }
  if (mode == MODE_MEDIAN && n > 0) {
    if (imu_median(s, n, &med) < 0) {
      fprintf(stderr, "imu_median: %s\n", strerror(errno));
      return -1;
    }
    print_sample("median", &med);
  }
  return 0;
}

int
main(int argc, char *argv[])
{
  struct imu  *imu;
  enum mode    mode = MODE_READ;
  int          samples = 8, timeout_ms = 1000, loops = 0, c, i;

  while ((c = getopt(argc, argv, "m:n:t:c:")) != -1) {
    switch (c) {
    case 'm':
      if (strcmp(optarg, "read") == 0) {
        mode = MODE_READ;
      } else if (strcmp(optarg, "fresh") == 0) {
        mode = MODE_FRESH;
      } else if (strcmp(optarg, "median") == 0) {
        mode = MODE_MEDIAN;
      } else {
        usage();
      }
      break;
    case 'n':
      samples = parse_int(optarg, 1, SAMPLE_MAX);
      break;
    case 't':
      timeout_ms = parse_int(optarg, -1, 60000);
      break;
    case 'c':
      loops = parse_int(optarg, 0, 1000000);
      break;
    default:
      usage();
    }
  }

  signal(SIGINT, on_signal);
  signal(SIGTERM, on_signal);

  test_median();

  if ((imu = imu_open(5000)) == NULL) {
    fprintf(stderr, "imu_open: %s\n", strerror(errno));
    return 1;
  }

  test_args(imu);

  for (i = 0; running && (loops == 0 || i < loops); i++) {
    if (run_sensor(imu, IMU_ACCEL, mode, samples, timeout_ms) < 0 ||
        run_sensor(imu, IMU_GYRO, mode, samples, timeout_ms) < 0) {
      break;
    }
  }

  imu_close(imu);
  printf("%d self-test failure(s)\n", failures);
  return failures ? 1 : 0;
}
