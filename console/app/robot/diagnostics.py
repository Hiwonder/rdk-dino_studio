"""Live hardware & runtime fault diagnostics for RDK Dino Studio.

Combines real-time `/api/state` servo/IMU/ToF telemetry with throttled tail
analysis of `robotd.service` logs so Studio can immediately pinpoint which
servo, daisy-chain wire, IMU, ToF, or camera link is failing.
"""

from __future__ import annotations

import re
import subprocess
import threading
import time

from app.robot.protocol import ACCESSORY_SERVO_LABELS, IDS, LABELS

ID_LABELS = dict(zip(IDS, LABELS))
ID_LABELS.update(ACCESSORY_SERVO_LABELS)
ID_LABELS[200] = "躯体 IMU"

# Physical daisy-chain order from mainboard / distribution hub outward.
CHAINS = (
    ("右腿", (10, 11, 12, 13, 14)),
    ("左腿", (20, 21, 22, 23, 24)),
    ("头部", (30, 31, 32, 33, 34)),
)
ALL_SERVO_IDS = set(IDS)

RE_MISSING_BRACKET = re.compile(r"missing(?: IDs)?[= ]+\[([0-9,\s]+)\]")
RE_STARTUP_SERVO_ID = re.compile(r"startup servo parameter check failed id=(\d+)")
RE_TORQUE_FAIL_ID = re.compile(r"HX torque state did not verify.*?ID (\d+)")
RE_MDNS_LOCAL = re.compile(r"[0-9a-f-]{8,}\.local\b", re.IGNORECASE)


def format_device(device_id: int) -> str:
    label = ID_LABELS.get(device_id)
    return f"{label}(ID {device_id})" if label else f"ID {device_id}"


def format_device_list(ids) -> str:
    ordered = sorted(set(ids))
    return "、".join(format_device(i) for i in ordered)


def diagnose_missing_ids(missing_ids: set[int]) -> tuple[str, str]:
    """Return (detail, hint) describing which servos/chains are missing."""
    servo_missing = missing_ids & ALL_SERVO_IDS
    imu_missing = 200 in missing_ids

    if len(servo_missing) >= 13:
        detail = f"全部舵机无应答（共 {len(servo_missing)} 个舵机" + (" + 躯体 IMU(ID 200)" if imu_missing else "") + "）"
        hint = "请检查电池/舵机 7.4V 供电开关、主板到舵机总线的 3P 主线是否松脱或插反"
        return detail, hint

    chain_notes = []
    hints = []
    explained = set()

    for chain_name, order in CHAINS:
        present_missing = [sid for sid in order if sid in servo_missing]
        if not present_missing:
            continue
        explained.update(present_missing)
        first_idx = order.index(present_missing[0])
        suffix = list(order[first_idx:])
        if present_missing == suffix and len(present_missing) >= 2:
            if first_idx == 0:
                chain_notes.append(f"{chain_name}整条支路掉线（{format_device_list(present_missing)}）")
                hints.append(f"请检查主板/分线板到 {format_device(order[0])} 的 3P 串联主线")
            else:
                upstream = order[first_idx - 1]
                chain_notes.append(f"{chain_name}总线断连（缺失 {format_device_list(present_missing)}）")
                hints.append(f"串联断点大概率在 {format_device(upstream)} → {format_device(order[first_idx])} 之间的 3P 舵机线或插头")
        elif len(present_missing) == 1:
            sid = present_missing[0]
            chain_notes.append(f"{chain_name}单个舵机无应答（{format_device(sid)}）")
            if first_idx == 0:
                hints.append(f"请检查 {format_device(sid)} 的供电/信号插头或舵机本体")
            else:
                upstream = order[first_idx - 1]
                hints.append(f"请检查 {format_device(upstream)} → {format_device(sid)} 排线或 {format_device(sid)} 舵机本体")
        else:
            chain_notes.append(f"{chain_name}多个舵机无应答（{format_device_list(present_missing)}）")
            hints.append(f"请检查{chain_name}对应舵机插头及供电接触")

    other_ids = (missing_ids - explained) - ({200} if imu_missing else set())
    if other_ids:
        chain_notes.append(f"其他设备无应答（{format_device_list(other_ids)}）")

    if imu_missing:
        if chain_notes:
            chain_notes.append("躯体 IMU(ID 200) 同时失联")
        else:
            chain_notes.append("躯体 IMU(ID 200) 无应答")
            hints.append("请检查躯体 IMU(ID 200) 总线连接线及接口")

    detail = "；".join(chain_notes) if chain_notes else f"设备无应答：{format_device_list(missing_ids)}"
    hint = "；".join(dict.fromkeys(hints)) if hints else "请检查对应舵机连接线与供电，修复后点击“重启服务”"
    return detail, hint


def _extract_missing_from_lines(lines: list[str]) -> tuple[set[int], int | None]:
    missing: set[int] = set()
    torque_fail_id: int | None = None
    for line in lines:
        m = RE_MISSING_BRACKET.search(line)
        if m:
            for tok in m.group(1).split(","):
                tok = tok.strip()
                if tok.isdigit():
                    missing.add(int(tok))
        m_start = RE_STARTUP_SERVO_ID.search(line)
        if m_start:
            missing.add(int(m_start.group(1)))
        m_tq = RE_TORQUE_FAIL_ID.search(line)
        if m_tq:
            torque_fail_id = int(m_tq.group(1))
            missing.add(torque_fail_id)
    return missing, torque_fail_id


class DiagnosticsCollector:
    """Throttled log & telemetry analyzer that never blocks /api/state."""

    def __init__(self, log_refresh_interval: float = 2.5):
        self._interval = log_refresh_interval
        self._lock = threading.Lock()
        self._last_log_check = 0.0
        self._log_items: list[dict] = []
        self._log_missing_ids: set[int] = set()
        self._bus_quarantined = False
        self._mediad_running = True

    def _run_journalctl(self, extra_args: list[str]) -> str:
        cmd = ["journalctl", "-u", "robotd.service", "--no-pager"] + extra_args
        for prefix in ([], ["sudo", "-n"]):
            try:
                proc = subprocess.run(
                    prefix + cmd,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL,
                    text=True,
                    timeout=1.5,
                    check=False,
                )
                if proc.returncode == 0 and proc.stdout.strip():
                    return proc.stdout
            except Exception:
                continue
        return ""

    def _is_mediad_running(self) -> bool:
        try:
            proc = subprocess.run(
                ["pgrep", "-x", "mediad"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=0.5,
                check=False,
            )
            return proc.returncode == 0
        except Exception:
            return True

    def _refresh_logs_if_needed(self) -> None:
        now = time.monotonic()
        with self._lock:
            if now - self._last_log_check < self._interval:
                return
            self._last_log_check = now

        mediad_up = self._is_mediad_running()
        journal = self._run_journalctl(["--since", "45 seconds ago", "-n", "120"])
        lines = journal.splitlines() if journal else []

        items: list[dict] = []
        missing_ids: set[int] = set()
        bus_quarantined = False
        torque_fail_id = None
        startup_bus_no_answer = False
        cam_no_sensor = False
        cam_isp_err = False
        cam_deferred = False
        webrtc_sessions = {}  # sessionId -> {'local': bool, 'completed': bool, 'ended': bool, 'ip': bool}
        webrtc_any_completed_after_end = False
        last_completed_idx = -1
        last_local_fail_count = 0

        last_bus_fail_idx = -1
        last_bus_recover_idx = -1

        for idx, line in enumerate(lines):
            if "bus reads recovered" in line:
                last_bus_recover_idx = idx
            if "bus read failed" in line or "HX sync_read timeout" in line or "HX read timeout" in line:
                last_bus_fail_idx = idx
                m = RE_MISSING_BRACKET.search(line)
                if m:
                    for tok in m.group(1).split(","):
                        tok = tok.strip()
                        if tok.isdigit():
                            missing_ids.add(int(tok))
            m_start = RE_STARTUP_SERVO_ID.search(line)
            if m_start:
                last_bus_fail_idx = idx
                missing_ids.add(int(m_start.group(1)))
            m_tq = RE_TORQUE_FAIL_ID.search(line)
            if m_tq:
                last_bus_fail_idx = idx
                torque_fail_id = int(m_tq.group(1))
                missing_ids.add(torque_fail_id)
            if "串口已隔离" in line or "startup status bus recovery failed" in line or "emergency torque release not verified" in line:
                bus_quarantined = True
            if "startup device check failed" in line or "no answer from the motor bus" in line:
                last_bus_fail_idx = idx
                startup_bus_no_answer = True
            if "No camera sensor found" in line or "无法打开 CSI 上的 IMX219" in line:
                cam_no_sensor = True
            if "hbn_vnode_set_attr failed" in line or "pipeline init failed" in line:
                cam_isp_err = True
            if "camera startup deferred while motion control is active" in line:
                cam_deferred = True
            if "ICE connection state" in line and "state=Completed" in line:
                last_completed_idx = idx
                last_local_fail_count = 0
            if RE_MDNS_LOCAL.search(line) and "candidate:" in line:
                m_sid = re.search(r'"sessionId":"([^"]+)"', line)
                if m_sid:
                    webrtc_sessions.setdefault(m_sid.group(1), {"local": False, "ended": False})["local"] = True
            if "endSession" in line:
                m_sid = re.search(r'"sessionId":"([^"]+)"', line)
                if m_sid and webrtc_sessions.get(m_sid.group(1), {}).get("local"):
                    webrtc_sessions[m_sid.group(1)]["ended"] = True
                    if idx > last_completed_idx:
                        last_local_fail_count += 1

        # If bus is quarantined (so robotd stopped polling sync_read), scan the
        # current boot's robotd log (since the latest service start) to recover
        # the exact servo IDs that triggered the quarantine.
        if bus_quarantined and not missing_ids:
            boot_log = self._run_journalctl(["-b", "-o", "cat"])
            if boot_log:
                boot_lines = boot_log.splitlines()
                start_idx = 0
                for i, ln in enumerate(boot_lines):
                    if "Starting Robot control daemon" in ln or "WARN starting build=" in ln:
                        start_idx = i
                hist_missing, hist_tq = _extract_missing_from_lines(boot_lines[start_idx:])
                missing_ids.update(hist_missing)
                if torque_fail_id is None:
                    torque_fail_id = hist_tq

        bus_still_failing = bus_quarantined or (last_bus_fail_idx > last_bus_recover_idx)
        if not bus_still_failing:
            missing_ids = set()
            startup_bus_no_answer = False

        if bus_still_failing:
            if missing_ids:
                detail, hint = diagnose_missing_ids(missing_ids)
                if bus_quarantined:
                    title = "舵机总线异常（串口已隔离）"
                    if torque_fail_id is not None:
                        detail = f"{format_device(torque_fail_id)} 卸力/状态未确认；{detail}"
                    hint = f"{hint}；修复后请点击左侧“重启服务”恢复"
                else:
                    title = "舵机总线掉线"
                items.append(dict(level="error", module="servo", title=title, detail=detail, hint=hint))
            elif bus_quarantined:
                items.append(dict(
                    level="error",
                    module="servo",
                    title="舵机串口已隔离",
                    detail="设备状态回复未确认，robotd 已隔离舵机总线以保护硬件",
                    hint="请检查舵机连线与供电，确认无松动后点击左侧“重启服务”恢复",
                ))
            elif startup_bus_no_answer:
                items.append(dict(
                    level="error",
                    module="servo",
                    title="舵机总线无应答",
                    detail="启动自检未收到任何舵机回复（HX sync_read timeout）",
                    hint="请检查 7.4V 电池开关、舵机供电以及主板到舵机总线的 3P 连接线",
                ))

        if not mediad_up:
            if not cam_no_sensor and not cam_isp_err and not cam_deferred:
                boot_cam = self._run_journalctl(["-b", "-n", "200"])
                if "No camera sensor found" in boot_cam or "无法打开 CSI 上的 IMX219" in boot_cam:
                    cam_no_sensor = True
                if "hbn_vnode_set_attr failed" in boot_cam or "pipeline init failed" in boot_cam:
                    cam_isp_err = True
                if "camera startup deferred while motion control is active" in boot_cam:
                    cam_deferred = True

            if cam_isp_err or cam_deferred:
                items.append(dict(
                    level="error",
                    module="camera",
                    title="摄像头未启动",
                    detail="相机 ISP 初始化异常或因运动控制激活被推迟启动",
                    hint="请先点击“关节卸力”退出运动控制，或点击左侧“重启服务”重新拉起图传",
                ))
            elif cam_no_sensor:
                items.append(dict(
                    level="error",
                    module="camera",
                    title="未检测到摄像头（CSI IMX219）",
                    detail="底层 I2C 未探测到 IMX219 传感器或寄存器读写超时",
                    hint="请断电检查 CSI 排线两端是否插紧、金手指方向是否正确，或更换排线/摄像头模组",
                ))
            else:
                items.append(dict(
                    level="warn",
                    module="camera",
                    title="图传服务未运行",
                    detail="mediad 进程当前未启动，8443 图传端口不可用",
                    hint="请等待几秒自动拉起，或点击左侧“重启服务”",
                ))
        elif last_local_fail_count >= 2:
            # Also confirm mediad doesn't already have an established Completed peer in this boot after last end
            items.append(dict(
                level="warn",
                module="camera",
                title="图传 WebRTC 握手超时（.local mDNS）",
                detail="板端摄像头正常，但浏览器连续多次仅发送 .local 匿名地址导致 ICE 无法直连",
                hint="请在浏览器打开 chrome://flags/#enable-webrtc-hide-local-ips-with-mdns 设为 Disabled 并重启浏览器",
            ))

        with self._lock:
            self._log_items = items
            self._log_missing_ids = missing_ids
            self._bus_quarantined = bus_quarantined
            self._mediad_running = mediad_up

    def analyze(self, state: dict) -> dict:
        self._refresh_logs_if_needed()
        with self._lock:
            log_items = list(self._log_items)
            log_missing = set(self._log_missing_ids)
            bus_quarantined = self._bus_quarantined

        items: list[dict] = []
        seen_keys: set[tuple[str, str]] = set()

        def add_item(item: dict):
            key = (item["module"], item["title"])
            if key not in seen_keys:
                seen_keys.add(key)
                items.append(item)

        servos = state.get("servos") or []
        state_offline_ids: set[int] = set()
        fault_servos: list[str] = []
        comm_error_servos: list[str] = []

        if state.get("online"):
            for s in servos:
                sid = s.get("id")
                if not isinstance(sid, int):
                    continue
                if s.get("online") is False:
                    state_offline_ids.add(sid)
                elif s.get("faults"):
                    f_txt = "、".join(str(x) for x in s["faults"])
                    temp = s.get("temperature")
                    extra = f"（{temp:.0f}°C）" if isinstance(temp, (int, float)) else ""
                    fault_servos.append(f"{format_device(sid)} {f_txt}{extra}")
                elif s.get("error"):
                    comm_error_servos.append(f"{format_device(sid)}：{s['error']}")

            imu = state.get("imu") or {}
            if imu and imu.get("valid") is False and not state.get("device_paused"):
                state_offline_ids.add(200)

        if fault_servos:
            add_item(dict(
                level="error",
                module="servo_fault",
                title="舵机硬件报警",
                detail="；".join(fault_servos),
                hint="请立即关节卸力检查对应关节是否卡死、过温或供电异常",
            ))

        if state_offline_ids:
            detail, hint = diagnose_missing_ids(state_offline_ids)
            add_item(dict(
                level="error",
                module="servo",
                title="舵机/IMU 离线",
                detail=detail,
                hint=hint,
            ))
        elif comm_error_servos:
            add_item(dict(
                level="error",
                module="servo",
                title="舵机通信异常",
                detail="；".join(comm_error_servos[:4]),
                hint="请检查对应舵机连线接触是否松动",
            ))

        for item in log_items:
            add_item(item)

        aux = state.get("aux_imu")
        if isinstance(aux, dict):
            aux_status = aux.get("status")
            if aux_status in ("not_detected", "communication_error", "timeout", "bus_unavailable", "error"):
                add_item(dict(
                    level="warn",
                    module="head_imu",
                    title="头部 IMU 异常",
                    detail=aux.get("error") or f"状态：{aux_status}",
                    hint="请检查头部 IMU（BMI088）I2C 排线连接",
                ))

        tof = state.get("tof")
        if isinstance(tof, dict):
            tof_status = tof.get("status")
            if tof_status in ("not_detected", "bus_unavailable", "communication_error", "timeout", "worker_error", "error"):
                add_item(dict(
                    level="warn",
                    module="tof",
                    title="ToF 测距传感器异常",
                    detail=tof.get("error") or f"状态：{tof_status}",
                    hint="请检查头部 ToF 传感器 I2C 连线（i2c-1）",
                ))

        health = (state.get("robot") or {}).get("health") or {}
        cpu_temp = health.get("cpu_temp_c")
        if isinstance(cpu_temp, (int, float)) and cpu_temp >= 92.0:
            add_item(dict(
                level="warn",
                module="thermal",
                title=f"CPU 温度过高（{cpu_temp:.0f}°C）",
                detail="接近 95°C 温控降频阈值，可能导致控制周期抖动",
                hint="请检查散热风扇是否正常运转及进出风口是否通畅",
            ))

        if state.get("online") is False and not any(i["module"] in ("servo", "system") for i in items):
            err_msg = state.get("error") or "尚未取得采集数据"
            add_item(dict(
                level="error",
                module="system",
                title="采集异常",
                detail=err_msg,
                hint="请检查 robotd 服务状态与舵机总线连接，必要时点击左侧“重启服务”",
            ))

        if items:
            primary = items[0]
            summary = f"{primary['title']}：{primary['detail']}"
        else:
            summary = ""

        return dict(
            summary=summary,
            items=items,
            missing_ids=sorted(state_offline_ids | log_missing),
            bus_quarantined=bus_quarantined,
        )
