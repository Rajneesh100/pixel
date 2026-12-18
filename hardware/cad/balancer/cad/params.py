"""Every dimension and mass in one place (mm, grams).

Axes: X = right, Y = forward (the screen side is the face), Z = up. Origin: on the ground under the axle.
Values marked MEASURE come from listings or typical parts; check them when the parts arrive.
"""
from dataclasses import dataclass, field


@dataclass
class Phone:
    name: str = "Redmi 4 (santoni)"
    w: float = 70.0
    h: float = 139.2
    t: float = 8.7
    mass: float = 150.0
    com_from_bottom: float = 139.2 / 2
    cam_from_top: float = 14.0
    grip_height: float = 55.0


@dataclass
class Parts:
    battery: tuple = (58.0, 68.0, 20.0)          # MEASURE  x, y, z
    battery_mass: float = 130.0                  # MEASURE
    motor_d: float = 25.0
    motor_len: float = 57.0                      # MEASURE  gearbox + can
    motor_tail: float = 6.0                      # MEASURE  solder tabs + wires behind the can
    motor_mass: float = 90.0                     # MEASURE
    shaft_len: float = 8.0
    wheel_d: float = 90.0
    wheel_w: float = 20.0
    wheel_mass: float = 35.0
    breadboard: tuple = (165.0, 55.0, 8.5)       # lies flat in the electronics tray
    breadboard_mass: float = 90.0                # board + ESP32 + modules + jumpers
    parts_above_board: float = 15.0              # tallest thing on the breadboard: ESP32 + camera on its headers
    as5600: tuple = (23.0, 23.0, 1.6)            # MEASURE


@dataclass
class Layout:
    wall: float = 3.0
    body_w: float = 66.0                         # battery 58 + walls + 1 mm each side
    body_d: float = 86.0                         # battery 68 + walls + 1 mm slack + 10 mm lead pocket at the front
    body_h: float = 30.0                         # the core: battery box with the hips; lid bosses clear the battery
    body_z0: float = 104.0
    battery_y: float = -5.0                      # pushed to the back wall; the lead pocket is in front
    battery_lead_gap: float = 10.0               # MEASURE  room for the lead and its bend; the pack fits either way round
    tray_boss_len: float = 6.0                   # tray-screw bosses hang this far into the core
    battery_slack: float = 1.0                   # the wrapped pack is not a perfect box
    link_x: float = 45.0                         # leg links run in the planes x = +-45
    link_t: float = 6.0
    link_w: float = 10.0
    plate_x: float = 64.0                        # foot plate centre; motor face flush with its outer side
    plate_t: float = 6.0
    pivot_gap: float = 20.0                      # vertical spacing of the two pivots, hip and foot
    hip_y: float = 60.0
    hip_z: float = 110.0                         # upper hip pivot
    foot_z: float = 90.0                         # upper foot pivot at rest, above the wheel axle (z 45)
    travel_up: float = 25.0                      # wheel moves up this far over a bump
    travel_down: float = 10.0                    # and droops this far into a dip
    band_post: tuple = (64.0, 70.0)              # on the hip ear, below the hips (y, z)
    band_r: float = 40.0                         # band post on the lower link, mm from the hip
    band_k: float = 1600.0                       # N/m per leg, all bands together, MEASURE; below ~1200 the legs fold onto the stop
    band_c: float = 3.0                          # N s/m per leg, MEASURE
    stop_r: float = 22.0                         # droop and bump stop pins touch the links this far from the hips
    ear_t: float = 7.0                           # hip ear plate thickness
    stop_peg_d: float = 6.0                      # printed peg with a rubber sleeve (silicone tube or heat-shrink)
    stop_peg_len: float = 7.0                    # from the ear face; ends 1 mm short of the band plane
    strut_top: tuple = (24.0, 124.0)             # strut upper eye on the core side (y, z)
    strut_r: float = 30.0                        # strut lower eye on the lower link, mm from the hip
    tray_w: float = 178.0                        # electronics tray on top of the core: breadboard + 3 mm walls + 3 mm air
    tray_d: float = 86.0                         # same depth as the core
    tray_floor: float = 3.0
    tray_h: float = 34.0                         # floor + breadboard + parts on it + 1 mm air + lid
    lid_t: float = 3.0
    clamp_base: float = 22.0                     # hollow: holds the micro-USB plug and turns its cable backwards
    otg_plug: tuple = (11.0, 8.0, 18.0)          # MEASURE  micro-USB overmold width, thickness, length
    usb_pair: tuple = (16.0, 8.0, 45.0)          # MEASURE  adapter USB-A socket + cable plug, joined
    as5600_hole_pitch: float = 16.0              # MEASURE  AS5600 board mounting holes
    motor_collar_len: float = 12.0
    clamp_d: float = 24.0
    printed_body_mass: float = 55.0
    link_mass: float = 8.0
    foot_block_mass: float = 22.0
    encoder_arm_mass: float = 10.0
    clamp_mass: float = 25.0
    tray_mass: float = 65.0                      # tray + lid
    shell_t: float = 1.6                         # cover wall, printed solid
    shell_gap: float = 3.0                       # air between the tray and the cover
    shell_r: float = 18.0                        # cover corner rounding
    shell_mass: float = 130.0
    shell_mass_max: float = 150.0
    tyre_clearance: float = 5.0


@dataclass
class Fasteners:
    insert_d: float = 4.1
    insert_depth: float = 5.5
    boss_d: float = 8.0
    min_wall: float = 1.5
    clear_d: float = 3.4
    head_d: float = 6.2
    head_h: float = 3.2
    fit: float = 0.25                            # per side, parts that slide or press together
    moving_gap: float = 1.0                      # between parts that move relative to each other
    bed: float = 179.0
    pla_density: float = 1.24                    # g/cm3
    fill_factor: float = 0.6                     # printed mass / solid mass (walls + 15-25 % infill)
    stock: dict = field(default_factory=lambda: {"insert": 50, "m3x6": 20, "m3x20": 20})


@dataclass
class Electrical:
    cells: int = 3
    cell_ocv: tuple = ((0.0, 3.30), (0.1, 3.55), (0.2, 3.65), (0.3, 3.70), (0.4, 3.74), (0.5, 3.78),
                       (0.6, 3.83), (0.7, 3.90), (0.8, 3.98), (0.9, 4.07), (1.0, 4.18))
    pack_r_int: float = 0.15                     # ohm, MEASURE
    r_on: float = 1.0                            # TB6612, ohm per bridge (high + low side)
    motor_v: float = 12.0                        # Robodo TGA25-370 figures
    motor_rpm: float = 425.0
    motor_i_free: float = 0.04
    motor_i_stall: float = 1.5
    motor_stall_kgcm: float = 4.4
    i_limit: float = 1.2                         # A per motor, TB6612 continuous; the firmware caps the duty to hold it
    gear_ratio: float = 21.3                     # MEASURE
    rotor_inertia: float = 6e-7                  # kg m2 at the motor, MEASURE
    backlash_deg: float = 1.5                    # MEASURE
    as5600_bits: int = 12
    gyro_noise_dps: float = 0.007                # BMI160, deg/s/sqrt(Hz)
    gyro_bias_dps: float = 0.3                   # residual after the start-up calibration
    gyro_bias_walk: float = 0.004                # deg/s/sqrt(s)
    accel_noise_ug: float = 180.0                # ug/sqrt(Hz)
    logic_current: float = 0.15                  # A from the pack: ESP32, sensors, buck losses, MEASURE
    vbat_noise: float = 0.03                     # V, ADC reading through the divider


@dataclass
class Sim:
    physics_hz: int = 1000
    control_hz: int = 200
    delay_steps: tuple = (1, 2)
    obs_frames: int = 4                          # newest first; covers the delay and lets the policy see trends
    episode_s: float = 10.0
    fall_deg: float = 45.0
    imu_alpha: float = 0.98                      # complementary filter, same as the firmware
    terrain_half: float = 12.0                   # m, the ground heightfield spans +-12 m; a 20 s run covers 8 m
    terrain_cell: float = 0.015                  # m per heightfield cell
    terrain_zmax: float = 2.0                    # m, heightfield range, centred on z = 0 (+-1 m)
    terrain_features: int = 900                  # ridges, mounds, troughs and potholes per run
    terrain_radius: float = 10.0                 # m, features are scattered evenly this far from the start
    max_slope_deg: float = 12.0                  # steepest hill grade plus tilt; see sim/README
    push_every_s: float = 3.0
    push_s: float = 0.15
    ranges: dict = field(default_factory=lambda: {
        "phone_mass": (120.0, 220.0),            # g
        "phone_h": (125.0, 170.0),               # mm
        "phone_w": (62.0, 80.0),
        "phone_com_dz": (-15.0, 15.0),           # mm from the phone's middle
        "phone_com_dy": (-2.0, 2.0),
        "extra_mass": (0.0, 150.0),              # g, the future character shell
        "extra_dz": (-20.0, 40.0),               # mm above the deck
        "soc": (0.2, 1.0),                       # firmware stops below 20 %
        "k_torque": (0.85, 1.15),                # motor constants, per side
        "k_r": (0.85, 1.15),
        "friction": (0.4, 1.2),
        "slope_deg": (-8.0, 8.0),
        "bump_h": (0.0, 30.0),                   # mm, tallest bump this run; each bump is 25-100 % of it
        "dip_h": (0.0, 25.0),                    # mm, deepest dip this run
        "hill_deg": (0.0, 12.0),                 # steepest grade of the rolling hills, capped by max_slope_deg
        "rough_mm": (0.0, 6.0),                  # fine natural unevenness, peak
        "push_n": (0.0, 3.0),                    # N for push_s; true-state controller survives 99.5 %
        "noise_scale": (0.5, 2.0),
        "init_pitch_deg": (-6.0, 6.0),
        "cmd_speed": (-0.4, 0.4),                # m/s
        "cmd_turn": (-1.0, 1.0),                 # rad/s
    })
    wired_share: float = 0.5
    still_share: float = 0.3                     # commands that ask the robot to stand still
    cmd_change_s: float = 3.0                    # mean time between new drive commands in a training run
    cmd_accel: float = 0.8                       # m/s^2, the speed command ramps toward its target
    turn_accel: float = 4.0                      # rad/s^2
    esp32_mhz: float = 240.0
    cycles_per_mac: float = 4.0                  # float multiply-add with two loads, no SIMD
    tanh_cycles: float = 150.0                   # newlib tanhf


@dataclass
class Robot:
    phone: Phone = field(default_factory=Phone)
    parts: Parts = field(default_factory=Parts)
    layout: Layout = field(default_factory=Layout)
    fasteners: Fasteners = field(default_factory=Fasteners)
    electrical: Electrical = field(default_factory=Electrical)
    sim: Sim = field(default_factory=Sim)


DEFAULT = Robot()


def wired(R: Robot = None) -> Robot:
    """Future version: no breadboard. The modules are wired directly and live in the core above the battery,
    and the tray shrinks to a lid the width of the core."""
    import copy
    W = copy.deepcopy(R or DEFAULT)
    W.layout.body_h = 40.0
    W.layout.tray_w = W.layout.body_w
    W.layout.tray_h = 6.0
    W.layout.tray_mass = 15.0
    W.parts.breadboard_mass = 40.0               # ESP32 + modules + short wires, no breadboard
    W.parts.breadboard = (60.0, 45.0, 0.0)
    W.parts.parts_above_board = 0.0
    return W
