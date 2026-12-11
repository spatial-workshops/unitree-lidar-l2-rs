# Unitree L2 wire protocol (Ethernet / UDP)

These are notes for `crates/lidar-kit/src/protocol.rs`. They come from Unitree's
[unilidar_sdk2](https://github.com/unitreerobotics/unilidar_sdk2), specifically
`unitree_lidar_protocol.h` and `unitree_lidar_utilities.h`. The command-packet details were
checked against the SDK's prebuilt `libunilidar_sdk2.a`.

## Transport

- The lidar (default `192.168.1.62`) sends UDP datagrams to the host (default `192.168.1.2`)
  on port **6201**.
- The host sends commands to the lidar's UDP port **6101**.
- Each datagram carries one packet. All values are little-endian.

## Framing

```
offset  size  field
0       4     magic 55 AA 05 0A
4       4     packet_type (uint32)
8       4     packet_size (uint32, whole packet incl. header + tail)
12      N     payload
12+N    4     crc32 of the payload only (IEEE, reflected 0xEDB88320, init/xorout 0xFFFFFFFF)
16+N    4     msg_type_check (0 when sent by the host)
20+N    2     reserved
22+N    2     tail 00 FF
```

## Packet types

| type | name | size | notes |
|---|---|---|---|
| 100 | user command | 32 | payload `uint32 cmd_type, uint32 cmd_value` |
| 101 | ACK | 40 | `packet_type, cmd_type, cmd_value, status` (1 = success) |
| 102 | 3D point data | 1044 | see below |
| 103 | 2D point data | 5528 | only in 2D work mode |
| 104 | IMU | 80 | `DataInfo`, quaternion xyzw, gyro xyz (rad/s), accel xyz (m/s²) |
| 105 | version | 104 | hw[4], sw[4], name[24], date[8] |

User commands (type 100):

| cmd_type | meaning | value |
|---|---|---|
| 1 | reset | 1 |
| 2 | standby | 0 = start rotating, 1 = stop / standby |
| 3 | version get | 0 |

## 3D point packet payload (1020 bytes)

```
0    DataInfo         seq, payload_size, stamp.sec, stamp.nsec      (4 × u32)
16   InsideState      sys_rot_period, com_rot_period (u32), dirty_index, packet_lost_up,
                      packet_lost_down, apd_temperature, apd_voltage, laser_voltage,
                      imu_temperature (f32)
52   CalibParam       a_axis_dist, b_axis_dist [m], theta_angle_bias, alpha_angle_bias,
                      beta_angle, xi_angle [rad], range_bias [mm], range_scale   (8 × f32)
84   com_horizontal_angle_start, com_horizontal_angle_step, scan_period, range_min, range_max,
     angle_min, angle_increment, time_increment                            (8 × f32)
116  point_num (u32)
120  ranges[300]      u16, raw distance
720  intensities[300] u8
```

Note: the size comments in the SDK header (1012 / 1036) are out of date. The structs really are
1020 / 1044 bytes.

## Polar → Cartesian (per sample j)

```
r     = range_scale * (ranges[j] + range_bias)           // metres; skip if ranges[j] == 0
α     = angle_min + alpha_angle_bias + j * angle_increment
θ     = com_horizontal_angle_start + theta_angle_bias + j * com_horizontal_angle_step
A     = (-cosβ·sinξ + sinβ·cosξ·sinα)·r + b_axis_dist
B     = cosα·cosξ·r
C     = ( sinβ·sinξ + cosβ·cosξ·sinα)·r
x     = cosθ·A − sinθ·B
y     = sinθ·A + cosθ·B
z     = C + a_axis_dist
```
