/*
* example.c - print IMU samples until Ctrl+C.
 */
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>

#include "imu.h"

static volatile sig_atomic_t running = 1;

static void
on_signal(int sig)
{
  (void)sig;
  running = 0;
}

/* Read and print one sensor. Returns 0 to keep going, -1 to stop. */
static int
read_print(struct imu *imu, enum imu_sensor sensor, const char *name)
{
  struct imu_sample  s[64];
  int    i, n;

  if ((n = imu_read(imu, s, 64, 1000, sensor)) < 0) {
    if (errno == EINTR)
      return 0;
    fprintf(stderr, "imu_read(%s): %s\n", name, strerror(errno));
    return -1;
  }
  for (i = 0; i < n; i++) {
    if (s[i].sensor != sensor)
      fprintf(stderr, "imu_read(%s): got sample from other sensor\n", name);
    printf("%-5s %lld  %9.4f %9.4f %9.4f\n", name,
        (long long)s[i].timestamp_ns, s[i].x, s[i].y, s[i].z);
  }
  return 0;
}

int
main(void)
{
  struct imu   *imu;
  struct imu_sample  bad;

  signal(SIGINT, on_signal);
  signal(SIGTERM, on_signal);

  if ((imu = imu_open(5000)) == NULL) {
    fprintf(stderr, "imu_open: %s\n", strerror(errno));
    return 1;
  }

  /* An invalid sensor must fail with EINVAL. */
  errno = 0;
  if (imu_read(imu, &bad, 1, 0, (enum imu_sensor)2) != -1 || errno != EINVAL)
    fprintf(stderr, "imu_read: invalid sensor not rejected\n");

  while (running) {
    if (read_print(imu, IMU_ACCEL, "accel") < 0 ||
        read_print(imu, IMU_GYRO, "gyro") < 0)
      break;
  }

  imu_close(imu);
  return 0;
}