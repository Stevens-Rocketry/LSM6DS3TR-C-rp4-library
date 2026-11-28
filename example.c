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

int
main(void)
{
  struct imu		*imu;
  struct imu_sample	 s[64];
  int			 i, n;

  signal(SIGINT, on_signal);
  signal(SIGTERM, on_signal);

  if ((imu = imu_open(5000)) == NULL) {
    fprintf(stderr, "imu_open: %s\n", strerror(errno));
    return 1;
  }

  while (running) {
    if ((n = imu_read(imu, s, 64, 1000)) < 0) {
      if (errno == EINTR)
        continue;
      fprintf(stderr, "imu_read: %s\n", strerror(errno));
      break;
    }
    for (i = 0; i < n; i++)
      printf("%-5s %lld  %9.4f %9.4f %9.4f\n",
          s[i].sensor == IMU_ACCEL ? "accel" : "gyro",
          (long long)s[i].timestamp_ns, s[i].x, s[i].y, s[i].z);
  }

  imu_close(imu);
  return 0;
}