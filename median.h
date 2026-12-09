/*
 * Code to produce median values of imu samples.
 */

#ifndef MEDIAN_H
#define MEDIAN_H

#define MEDIAN_MAX	64

struct imu_sample;

/*
 * Per-axis median of in[0..n-1] (1 <= n <= 64, all from one sensor) into
 * *out, with the newest timestamp. Returns 0, or -1 with errno = EINVAL.
 */
int		 imu_median(const struct imu_sample *in, int n,
            struct imu_sample *out);

#endif //MEDIAN_H
