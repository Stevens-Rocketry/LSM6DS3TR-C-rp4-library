/*
 * Code to produce median values of imu samples.
 */

#include "median.h"

#include <errno.h>
#include <stdlib.h>

#include "imu.h"

static int
cmp_double(const void *a, const void *b)
{
    double	x = *(const double *)a, y = *(const double *)b;

    return (x > y) - (x < y);
}

/* Median of v[0..n-1]; sorts v in place. */
static double
median_of(double *v, int n)
{
    qsort(v, n, sizeof(v[0]), cmp_double);
    if (n % 2) {
        return v[n / 2];
    }
    return (v[n / 2 - 1] + v[n / 2]) / 2.0;
}

int
imu_median(const struct imu_sample *in, int n, struct imu_sample *out)
{
    double	x[MEDIAN_MAX], y[MEDIAN_MAX], z[MEDIAN_MAX];
    int64_t	newest;
    int	i;

    if (n <= 0 || n > MEDIAN_MAX) {
        errno = EINVAL;
        return -1;
    }

    newest = in[0].timestamp_ns;
    for (i = 0; i < n; i++) {
        if (in[i].sensor != in[0].sensor) {
            errno = EINVAL;
            return -1;
        }
        x[i] = in[i].x;
        y[i] = in[i].y;
        z[i] = in[i].z;
        if (in[i].timestamp_ns > newest)
            newest = in[i].timestamp_ns;
    }

    out->sensor = in[0].sensor;
    out->x = median_of(x, n);
    out->y = median_of(y, n);
    out->z = median_of(z, n);
    out->timestamp_ns = newest;
    return 0;
}