/*
 * imu.c - see imu.h
 */
#include <sys/file.h>

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "imu.h"

#define IIO_DIR		"/sys/bus/iio/devices"
#define LOCK_FILE	"/run/imu.lock"

/* Fixed configuration, identical for every user. */
#define SAMPLE_RATE	"104"			/* Hz */
#define TIMESTAMP_CLOCK	"monotonic"
#define BUFFER_LENGTH	"256"			/* samples */
#define WATERMARK	"4"			/* samples per wakeup */
#define WARMUP_SAMPLES	4			/* 38 ms at 104 Hz, Ton = 35 ms */
#define WARMUP_TIMEOUT_MS	500		/* ms before warmup times out */
#define ACCEL_SCALE	"0.001196411"		/* +-4 g, m/s^2 per LSB */
#define GYRO_SCALE	"0.000152716"		/* +-250 dps, rad/s per LSB */

/*
 * One buffer record as the driver delivers it on this chip:
 * x, y, z (le:s16), 2 bytes padding, timestamp (le:s64).
 * The layout is checked against sysfs in check_and_enable().
 */
struct record {
	int16_t	xyz[3];
	int16_t	pad;
	int64_t	timestamp;
};
_Static_assert(sizeof(struct record) == 16, "unexpected record size");

struct sensor {
	int	dev;		/* N in iio:deviceN */
	int	fd;		/* /dev/iio:deviceN */
	double	scale;		/* raw -> SI units */
};

struct imu {
	int		lock_fd;
	struct sensor	s[2];	/* indexed by enum imu_sensor */
};

static const char *dev_name[2]	= { "lsm6ds3tr-c_accel", "lsm6ds3tr-c_gyro" };
static const char *chan_type[2]	= { "accel", "anglvel" };
static const char *scale[2]	= { ACCEL_SCALE, GYRO_SCALE };

/* ---------- sysfs ---------- */

static int
write_attr(int dev, const char *attr, const char *val)
{
	char	path[256];
	int	fd, ok;

	snprintf(path, sizeof(path), IIO_DIR "/iio:device%d/%s", dev, attr);
	if ((fd = open(path, O_WRONLY | O_CLOEXEC)) < 0)
		return -1;
	ok = write(fd, val, strlen(val)) == (ssize_t)strlen(val);
	close(fd);
	return ok ? 0 : -1;
}

static int
read_attr(int dev, const char *attr, char *buf, size_t len)
{
	char	path[256];
	int	fd;
	ssize_t	n;

	snprintf(path, sizeof(path), IIO_DIR "/iio:device%d/%s", dev, attr);
	if ((fd = open(path, O_RDONLY | O_CLOEXEC)) < 0)
		return -1;
	n = read(fd, buf, len - 1);
	close(fd);
	if (n <= 0)
		return -1;
	buf[n] = '\0';
	buf[strcspn(buf, "\n")] = '\0';
	return 0;
}

/* Return N of the iio:deviceN with the given name, or -1. */
static int
find_device(const char *name)
{
	DIR		*d;
	struct dirent	*e;
	char		 buf[64];
	int		 dev, found = -1;

	if ((d = opendir(IIO_DIR)) == NULL)
		return -1;
	while (found < 0 && (e = readdir(d)) != NULL) {
		if (sscanf(e->d_name, "iio:device%d", &dev) != 1)
			continue;
		if (read_attr(dev, "name", buf, sizeof(buf)) == 0 &&
		    strcmp(buf, name) == 0)
			found = dev;
	}
	closedir(d);
	if (found < 0)
		errno = ENODEV;
	return found;
}

/* ---------- setup ---------- */

/* Enable x, y, z and timestamp, checking they match struct record. */
static int
check_and_enable(int dev, const char *type)
{
	static const char *axis[3] = { "x", "y", "z" };
	char	chan[32], attr[64], buf[32];
	int	i;

	for (i = 0; i < 4; i++) {
		if (i < 3)
			snprintf(chan, sizeof(chan), "in_%s_%s", type, axis[i]);
		else
			snprintf(chan, sizeof(chan), "in_timestamp");

		snprintf(attr, sizeof(attr), "scan_elements/%s_en", chan);
		if (write_attr(dev, attr, "1") < 0)
			return -1;

		snprintf(attr, sizeof(attr), "scan_elements/%s_index", chan);
		if (read_attr(dev, attr, buf, sizeof(buf)) < 0)
			return -1;
		if (atoi(buf) != i)
			goto mismatch;

		snprintf(attr, sizeof(attr), "scan_elements/%s_type", chan);
		if (read_attr(dev, attr, buf, sizeof(buf)) < 0)
			return -1;
		if (strcmp(buf, i < 3 ? "le:s16/16>>0" : "le:s64/64>>0") != 0)
			goto mismatch;
	}
	return 0;

mismatch:
	errno = EPROTO;
	return -1;
}

/* Read and drop the first WARMUP_SAMPLES records after enabling. */
static int
discard_warmup(struct sensor *s)
{
	struct pollfd	 pfd;
	struct record	 rec[WARMUP_SAMPLES];
	ssize_t		 n;
	int		 r, done = 0;

	pfd.fd = s->fd;
	pfd.events = POLLIN;

	while (done < WARMUP_SAMPLES) {
		r = poll(&pfd, 1, WARMUP_TIMEOUT_MS);
		if (r < 0) {
			return -1;
		}
		if (r == 0) {
			errno = ETIMEDOUT;
			return -1;
		}
		if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
			errno = EIO;
			return -1;
		}
		n = read(s->fd, rec, (WARMUP_SAMPLES - done) * sizeof(rec[0]));
		if (n < 0 && errno == EAGAIN) {
			continue;
		}
		if (n < 0) {
			return -1;
		}
		done += n / (ssize_t)sizeof(rec[0]);
	}
	return 0;
}

static int
start_sensor(struct sensor *s, int id)
{
	char	attr[64], buf[32];

	if ((s->dev = find_device(dev_name[id])) < 0) {
		return -1;
	}

	/* Settings can only change while the buffer is off. */
	write_attr(s->dev, "buffer/enable", "0");

	snprintf(attr, sizeof(attr), "in_%s_scale", chan_type[id]);
	if (write_attr(s->dev, "sampling_frequency", SAMPLE_RATE) < 0 ||
	    write_attr(s->dev, "current_timestamp_clock", TIMESTAMP_CLOCK) < 0 ||
	    write_attr(s->dev, attr, scale[id]) < 0 ||
	    check_and_enable(s->dev, chan_type[id]) < 0) {
		return -1;
	    }
	s->scale = strtod(scale[id], NULL);

	if (write_attr(s->dev, "buffer/length", BUFFER_LENGTH) < 0 ||
	    write_attr(s->dev, "buffer/watermark", WATERMARK) < 0 ||
	    write_attr(s->dev, "buffer/enable", "1") < 0) {
		return -1;
	    }

	snprintf(buf, sizeof(buf), "/dev/iio:device%d", s->dev);
	if ((s->fd = open(buf, O_RDONLY | O_NONBLOCK | O_CLOEXEC)) < 0) {
		return -1;
	}

	if (discard_warmup(s) < 0) {
		return -1;
	}
	return 0;
}

static void
stop_sensor(struct sensor *s)
{
	if (s->fd >= 0)
		close(s->fd);
	if (s->dev >= 0)
		write_attr(s->dev, "buffer/enable", "0");
}

/* flock() with a timeout in ms (-1 = forever, 0 = try once). */
static int
take_lock(int fd, int timeout_ms)
{
	if (timeout_ms < 0)
		return flock(fd, LOCK_EX);

	while (flock(fd, LOCK_EX | LOCK_NB) < 0) {
		if (errno != EWOULDBLOCK)
			return -1;
		if (timeout_ms <= 0) {
			errno = ETIMEDOUT;
			return -1;
		}
		usleep(10 * 1000);
		timeout_ms -= 10;
	}
	return 0;
}

/* Convert one raw record into out. */
static void
convert_record(const struct sensor *s, enum imu_sensor sensor,
	const struct record *rec, struct imu_sample *out)
{
	out->sensor = sensor;
	out->x = rec->xyz[0] * s->scale;
	out->y = rec->xyz[1] * s->scale;
	out->z = rec->xyz[2] * s->scale;
	out->timestamp_ns = rec->timestamp;
}

/* ---------- public ---------- */

struct imu *
imu_open(int timeout_ms)
{
	struct imu	*imu;
	int		 i, err;

	if ((imu = calloc(1, sizeof(*imu))) == NULL)
		return NULL;
	for (i = 0; i < 2; i++)
		imu->s[i].dev = imu->s[i].fd = -1;

	imu->lock_fd = open(LOCK_FILE, O_RDWR | O_CREAT | O_CLOEXEC, 0666);
	if (imu->lock_fd < 0 || take_lock(imu->lock_fd, timeout_ms) < 0)
		goto fail;

	for (i = 0; i < 2; i++)
		if (start_sensor(&imu->s[i], i) < 0)
			goto fail;
	return imu;

fail:
	err = errno;
	imu_close(imu);
	errno = err;
	return NULL;
}

void
imu_close(struct imu *imu)
{
	if (imu == NULL)
		return;
	stop_sensor(&imu->s[IMU_ACCEL]);
	stop_sensor(&imu->s[IMU_GYRO]);
	if (imu->lock_fd >= 0)
		close(imu->lock_fd);		/* releases the lock */
	free(imu);
}

int
imu_read(struct imu *imu, struct imu_sample *out, int max, int timeout_ms, enum imu_sensor sensor)
{
	struct pollfd	 pfd;
	struct record	 rec[SAMPLE_MAX];
	struct sensor	*s;
	ssize_t		n;
	int			want, count = 0;

	if (sensor != IMU_ACCEL && sensor != IMU_GYRO) {
		errno = EINVAL;
		return -1;
	}

	pfd.fd = imu->s[sensor].fd;
	pfd.events = POLLIN;

	if ((n = poll(&pfd, 1, timeout_ms)) <= 0)
		return n;			/* 0 = timeout, -1 = error */

	if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
		errno = EIO;
		return -1;
	}

	s = &imu->s[sensor];

	while (pfd.revents & POLLIN && count < max) {
		want = max - count;
		if (want > SAMPLE_MAX)
			want = SAMPLE_MAX;
		n = read(s->fd, rec, want * sizeof(rec[0]));
		if (n < 0 && errno == EAGAIN)
			break;
		if (n < 0)
			return -1;

		for (int j = 0; j < n / (ssize_t)sizeof(rec[0]); j++) {
			convert_record(s, sensor, &rec[j], &out[count]);
			count++;
		}

		if (n < (ssize_t)(want * sizeof(rec[0])))
			break;		/* buffer drained */
	}
	return count;
}

int
imu_read_fresh(struct imu *imu, struct imu_sample *out, int max, int timeout_ms, enum imu_sensor sensor)
{
	struct pollfd	 pfd;
	struct record	 rec[SAMPLE_MAX];
	struct sensor	*s;
	ssize_t		n;
	int			count = 0;

	if ((sensor != IMU_ACCEL && sensor != IMU_GYRO) || max <= 0) {
		errno = EINVAL;
		return -1;
	}

	pfd.fd = imu->s[sensor].fd;
	pfd.events = POLLIN;

	if ((n = poll(&pfd, 1, timeout_ms)) <= 0)
		return n;			/* 0 = timeout, -1 = error */

	if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
		errno = EIO;
		return -1;
	}

	s = &imu->s[sensor];

	while (pfd.revents & POLLIN) {
		n = read(s->fd, rec, SAMPLE_MAX * sizeof(rec[0]));
		if (n < 0 && errno == EAGAIN)
			break;
		if (n < 0)
			return -1;

		for (int j = 0; j < n / (ssize_t)sizeof(rec[0]); j++) {
			convert_record(s, sensor, &rec[j], &out[count % max]);
			count++;
		}

		if (n < (ssize_t)(SAMPLE_MAX * sizeof(rec[0])))
			break;		/* buffer drained */
	}
	return count > max ? max : count;
}

int
imu_fd(const struct imu *imu, enum imu_sensor sensor)
{
	return imu->s[sensor].fd;
}