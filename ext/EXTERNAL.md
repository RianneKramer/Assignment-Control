# External Files

In the external files folder I have put all the files that are needed to run this project that require different tooling from ROS2. ROS2 does not build or use anything in this folder.

## `imu_main.cpp`

This is the imu code that is run on the ESP32. It is build with Arduino/PlatformIO. It needs the `MPU6500_WE` library (MPU9250_WE family), `Wire` and `Preferences`.

- **Sensor:** an MPU6500 (sold as MPU6050, WHO_AM_I `0x70`) on I2C address `0x68`, SDA on pin 8 and SCL on pin 9. Accelerometer range is 2 g and gyroscope range is 500 deg/s.
- **Serial:** 115200 baud over USB. The ESP32 shows up as `/dev/ttyACM0` on the device used for testing (USB CDC, so the baud rate is ignored there) and may be `/dev/ttyUSB0` on other computers.
- **Data line:** one line every 500 ms (`period_ms`): `t,ax,ay,az,gx,gy,gz\n`. `t` is the ESP32 time in milliseconds since boot (`millis()`, 32 bit), acceleration is in m/s^2 and angular velocity in rad/s, both with 3 decimals and the calibration offsets already subtracted. This is the format that `ImuLineParser` in `imu_hardware_interface_pkg` reads.
- **Status lines:** the firmware also prints plain text lines (`MPU6500 not found`, `Sensor read failed`, `Not calibrated, send 'c' to calibrate`, calibration messages). These do not have seven numbers, so the ROS2 hardware plugin drops them and counts them as invalid lines.
- **Calibration:** put the board flat and still with Z up and send the character `c` over the serial port (for example with a serial terminal). It averages 1000 samples, rejects the calibration if the board moved or is not flat, and stores the offsets in flash (`Preferences`), so it survives a reset. Gravity is kept on Z.
  Do this while the ROS2 plugin is not running, because only one program should read the port at a time. The plugin never writes to the port.

If the line format in `imu_main.cpp` changes, update `ImuLineParser` (and the assumptions A3/A4 in `PLAN.md`) to match.
