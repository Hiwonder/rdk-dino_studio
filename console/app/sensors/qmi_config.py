"""Full-scale and register settings for the auxiliary QMI8658."""

ACCEL_FULL_SCALE_G = 8
GYRO_FULL_SCALE_DPS = 1024
ACTIVE_CONFIG = bytes.fromhex("40 23 63 00 11 00 83")
LEGACY_ACTIVE_CONFIG = bytes.fromhex("40 03 43 00 11 00 83")
LEGACY_ASYNC_CONFIG = LEGACY_ACTIVE_CONFIG[:-1] + b"\x03"
# 保留板端旧寄存器设置，以便升级时识别已有标定和中断采样状态。
LEGACY_CONFIGURATIONS = (
    LEGACY_ASYNC_CONFIG,
    LEGACY_ACTIVE_CONFIG,
    bytes.fromhex("40 03 53 00 11 00 83"),
    bytes.fromhex("40 03 63 00 11 00 83"),
)
PROFILE_CONFIGURATIONS = tuple(config.hex() for config in (ACTIVE_CONFIG, *LEGACY_CONFIGURATIONS))
