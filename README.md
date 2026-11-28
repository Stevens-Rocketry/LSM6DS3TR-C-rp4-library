# LSM6DS3TR-C-rp4-library

C library (`libimu`) for reading the payload's LSM6DS3TR-C accelerometer and gyroscope on the Raspberry Pi 4, through the kernel's `st_lsm6dsx` IIO driver.

## Requirements

- Raspberry Pi 4 with the LSM6DS3TR-C on I2C1 at address `0x6A`, and its INT1 pin wired to a GPIO
- Kernel with the `st_lsm6dsx` driver (`CONFIG_IIO_ST_LSM6DSX`, `CONFIG_IIO_ST_LSM6DSX_I2C`) and a device tree overlay describing the chip and its interrupt
- gcc, make
- Root access, for the sysfs writes and the lock file in `/run`

## Build

```sh
make
```

This builds `libimu.a`, `libimu.so.1` (with a `libimu.so` symlink) and the `example` program.

## Install

```sh
sudo install -m 0644 imu.h /usr/include/
sudo install -m 0755 libimu.so.1 /usr/lib/
sudo ln -sf libimu.so.1 /usr/lib/libimu.so
```

## Usage

```c
#include <err.h>
#include <imu.h>

struct imu		*imu;
struct imu_sample	 s[64];
int			 n;

if ((imu = imu_open(5000)) == NULL)
	err(1, "imu_open");

n = imu_read(imu, s, 64, 1000);
/* s[0..n-1]: sensor, x, y, z, timestamp_ns */

imu_close(imu);
```

Link with `-limu`.

| Function | Does |
|---|---|
| `imu_open(timeout_ms)` | Waits for the IMU (`-1` forever, `0` try once), configures it and starts both sensors |
| `imu_read(imu, out, max, timeout_ms)` | Waits for data and copies up to `max` samples into `out`. Returns the count, `0` if none |
| `imu_fd(imu, sensor)` | File descriptor of one sensor, for your own `poll()` loop |
| `imu_close(imu)` | Stops the sensors and releases the IMU |

On failure, `imu_open` returns `NULL` and `imu_read` returns `-1`, with `errno` set:

| errno | Meaning |
|---|---|
| `ETIMEDOUT` | Another process still holds the IMU |
| `ENODEV` | IIO devices not found: driver not loaded or overlay not applied |
| `EPROTO` | The driver's buffer layout doesn't match the library |
| `EACCES` | Not running as root |

## Test

```sh
cat /sys/bus/iio/devices/iio:device*/name   # lsm6ds3tr-c_accel and lsm6ds3tr-c_gyro
sudo ./example                              # prints samples until Ctrl+C
```

With the board lying flat, one accel axis should read about ±9.8 m/s² and the gyro should read near 0.

---

## How it works

`imu_open` finds the `lsm6ds3tr-c_accel` and `lsm6ds3tr-c_gyro` IIO devices by name, applies the fixed configuration, enables the x, y, z and timestamp channels, and starts each device's buffer. `imu_read` reads whole buffer records and converts them to SI units.

### One process at a time

The IMU is shared through an exclusive `flock()` on `/run/imu.lock`. `imu_open` takes the lock and `imu_close` releases it, handing the IMU to the next process waiting in `imu_open`. If a process exits or crashes without closing, the kernel releases the lock, and the next `imu_open` resets the device before configuring it.

### Fixed configuration

Every user gets the same settings. They are constants at the top of `imu.c`.

| Setting | Value |
|---|---|
| Sample rate | 104 Hz |
| Accel range | ±4 g |
| Gyro range | ±250 °/s |
| Timestamp clock | `CLOCK_MONOTONIC` |
| Kernel buffer | 256 samples |
| Watermark | 4 samples per wakeup |

### Samples

- Accel values are in m/s², gyro values in rad/s.
- The first 4 samples of each sensor after `imu_open` are dropped, covering the sensor's 35 ms turn-on time.
- Samples come out oldest first. Within one `imu_read` call they are grouped by sensor, not interleaved in time order; use `sensor` and `timestamp_ns` to match them up.
- At `imu_open`, the channel indexes and types in sysfs are checked against the fixed 16-byte record. A mismatch fails with `EPROTO`.

## Layout

| What | Where |
|---|---|
| Public API | `imu.h` |
| Implementation and fixed configuration | `imu.c` |
| Example program | `example.c` |