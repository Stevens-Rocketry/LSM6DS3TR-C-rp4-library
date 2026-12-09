/*
* imu.h - LSM6DS3TR-C access for the payload (st_lsm6dsx IIO driver).
 *
 * One process holds the IMU at a time. imu_open() waits for it,
 * imu_close() hands it to the next process.
 */
#ifndef IMU_H
#define IMU_H

#include <stdint.h>

#define SAMPLE_MAX	64

enum imu_sensor {
  IMU_ACCEL,
  IMU_GYRO,
};

struct imu_sample {
  enum imu_sensor	sensor;
  double		x, y, z;	/* accel: m/s^2, gyro: rad/s */
  int64_t		timestamp_ns;	/* CLOCK_MONOTONIC */
};

struct imu;

/*
 * Wait up to timeout_ms for the IMU (-1 = forever, 0 = try once),
 * then configure and start it. Returns NULL with errno set on failure.
 */
struct imu	*imu_open(int timeout_ms);

/* Stop the IMU and release it. */
void		 imu_close(struct imu *imu);

/*
 * Wait up to timeout_ms for data and copy up to max samples into out.
 * Returns the number of samples (0 if none), or -1 with errno set.
 */
int		 imu_read(struct imu *imu, struct imu_sample *out, int max,
                    int timeout_ms, enum imu_sensor sensor);

/*
 * Drain one sensor and keep the newest max samples in out (a ring,
 * not time-ordered). Returns the count, 0 if none, or -1 with errno set.
 */
int		 imu_read_fresh(struct imu *imu, struct imu_sample *out, int max,
                    int timeout_ms, enum imu_sensor sensor);

/* File descriptor of one sensor */
int		 imu_fd(const struct imu *imu, enum imu_sensor sensor);

/*
 * Per-axis median of in[0..n-1] (1 <= n <= 64, all from one sensor) into
 * *out, with the newest timestamp. Returns 0, or -1 with errno = EINVAL.
 */
extern int imu_median(const struct imu_sample *in, int n, struct imu_sample *out);

#endif /* IMU_H */
