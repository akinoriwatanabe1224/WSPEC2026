"""Auto制御を止めずにセンサ値と運転状態をTWELITE送信する。"""

from __future__ import annotations

import math
import queue
import re
import threading
import time
from collections import deque
from contextlib import ExitStack
from dataclasses import dataclass
from typing import Any

from config import MOTOR_POLE_PAIRS, TWELITE_BAUDRATE, TWELITE_SERIAL_PORT
from src.motor_controller.vesc_usb.log_vesc_usb import get_value
from src.sensors.ads1015 import Ads1015, Ads1015ChannelReading
from src.sensors.bme280 import Bme280, Bme280Reading
from src.sensors.bno055 import Bno055, Bno055Reading
from src.twelite.sensor_telemetry import build_telemetry_messages
from src.twelite.remote_protocol import AppUartFrame, AppUartStreamDecoder
from src.twelite.twelite_uart import APP_UART, TweliteUart


AUTO_SENSOR_CSV_HEADER = [
    "auto_state",
    "sensor_sample_age_s",
    "bno_heading_deg",
    "bno_roll_deg",
    "bno_pitch_deg",
    "bno_accel_x_m_s2",
    "bno_accel_y_m_s2",
    "bno_accel_z_m_s2",
    "bno_gyro_x_deg_s",
    "bno_gyro_y_deg_s",
    "bno_gyro_z_deg_s",
    "bno_mag_x_ut",
    "bno_mag_y_ut",
    "bno_mag_z_ut",
    "bno_temperature_c",
    "bno_cal_sys",
    "bno_cal_gyr",
    "bno_cal_acc",
    "bno_cal_mag",
    "bno_system_status",
    "bno_system_error",
    "bme_temperature_c",
    "bme_pressure_hpa",
    "bme_humidity_percent",
    "bme_altitude_m",
    "ads_a0_6s1_v",
    "ads_a1_6s2_v",
    "ads_a2_2s1_v",
    "sensor_error",
    "twelite_error",
]


@dataclass(frozen=True)
class MotionTelemetrySnapshot:
    state: str = "STARTING"
    position_m: float = 0.0
    remaining_m: float = 0.0
    duty_percent: float = 0.0
    motor_rpm: float | None = None
    motor_temperature_c: float | None = None


@dataclass(frozen=True)
class SensorTelemetrySnapshot:
    measured_monotonic: float | None = None
    imu: Bno055Reading | None = None
    environment: Bme280Reading | None = None
    batteries: tuple[Ads1015ChannelReading, ...] = ()
    error: str = "not initialized"

    def csv_values(
        self,
        state: str,
        now_monotonic: float,
        twelite_error: str,
    ) -> list[Any]:
        age = (
            max(0.0, now_monotonic - self.measured_monotonic)
            if self.measured_monotonic is not None
            else None
        )
        imu = self.imu
        environment = self.environment
        batteries = self.batteries
        euler = imu.euler_deg if imu is not None else (None, None, None)
        acceleration = (
            imu.acceleration_m_s2 if imu is not None else (None, None, None)
        )
        gyroscope = (
            imu.gyroscope_deg_s if imu is not None else (None, None, None)
        )
        magnetic = (
            imu.magnetic_field_ut if imu is not None else (None, None, None)
        )
        calibration = imu.calibration if imu is not None else (None,) * 4
        battery_voltages: list[float | None] = [None, None, None]
        for index, reading in enumerate(batteries[:3]):
            battery_voltages[index] = reading.battery_voltage_v

        return [
            state,
            age,
            *euler,
            *acceleration,
            *gyroscope,
            *magnetic,
            imu.temperature_c if imu is not None else None,
            *calibration,
            imu.system_status if imu is not None else None,
            imu.system_error if imu is not None else None,
            environment.temperature_c if environment is not None else None,
            environment.pressure_pa / 100.0 if environment is not None else None,
            environment.humidity_percent if environment is not None else None,
            environment.altitude_m if environment is not None else None,
            *battery_voltages,
            self.error,
            twelite_error,
        ]


class _SensorBundle:
    """3個のI2Cセンサーをまとめて確実に閉じる。"""

    def __init__(self) -> None:
        self.stack = ExitStack()
        try:
            self.imu = self.stack.enter_context(Bno055())
            self.environment = self.stack.enter_context(Bme280())
            self.batteries = self.stack.enter_context(Ads1015())
        except BaseException:
            self.stack.close()
            raise

    def read(
        self,
        sea_level_pressure_hpa: float,
    ) -> SensorTelemetrySnapshot:
        imu = self.imu.read()
        environment = self.environment.read(sea_level_pressure_hpa)
        batteries = self.batteries.read_battery_channels()
        return SensorTelemetrySnapshot(
            measured_monotonic=time.monotonic(),
            imu=imu,
            environment=environment,
            batteries=batteries,
            error="",
        )

    def close(self) -> None:
        self.stack.close()


def _finite_text(value: float | None, digits: int) -> str:
    if value is None or not math.isfinite(value):
        return "NA"
    return f"{value:.{digits}f}"


def _clean_token(text: str, maximum_characters: int = 32) -> str:
    token = re.sub(r"[^A-Za-z0-9_+>.:-]+", "_", text.strip())
    return token[:maximum_characters] or "UNKNOWN"


def _truncate_utf8(text: str, maximum_bytes: int) -> str:
    encoded = text.encode("utf-8")
    if len(encoded) <= maximum_bytes:
        return text
    return encoded[:maximum_bytes].decode("utf-8", errors="ignore")


def build_auto_status_message(
    sequence: int,
    snapshot: MotionTelemetrySnapshot,
) -> str:
    """2 Hzで送る距離・状態・VESC情報を80 byte以内にする。"""
    state = _clean_token(snapshot.state, 20)
    message = (
        f"S,{sequence % 1_000_000:06d},{state},"
        f"D,{_finite_text(snapshot.position_m, 2)},"
        f"R,{_finite_text(snapshot.remaining_m, 2)},"
        f"U,{_finite_text(snapshot.duty_percent, 1)},"
        f"M,{_finite_text(snapshot.motor_rpm, 0)},"
        f"T,{_finite_text(snapshot.motor_temperature_c, 1)}"
    )
    if len(message.encode("utf-8")) > 80:
        raise ValueError(f"Auto状態テレメトリが80 byteを超えました: {message}")
    return message


def build_auto_event_message(sequence: int, event: str) -> str:
    """状態変化や停止理由を優先送信する。"""
    prefix = f"E,{sequence % 1_000_000:06d},"
    cleaned = event.replace("\r", " ").replace("\n", " ")
    cleaned = _truncate_utf8(cleaned, 80 - len(prefix.encode("ascii")))
    return prefix + cleaned


class AutoTelemetryWorker:
    """無線・I2C異常をAuto制御スレッドへ伝播させない送信ワーカー。"""

    def __init__(
        self,
        port: str = TWELITE_SERIAL_PORT,
        baudrate: int = TWELITE_BAUDRATE,
        state_rate_hz: float = 2.0,
        sensor_rate_hz: float = 1.0,
        minimum_packet_gap_seconds: float = 0.10,
        reconnect_seconds: float = 5.0,
        sea_level_pressure_hpa: float = 1013.25,
        allowed_remote_addresses: set[int] | None = None,
    ) -> None:
        if state_rate_hz <= 0 or sensor_rate_hz <= 0:
            raise ValueError("テレメトリ送信周期は0より大きくしてください")
        if minimum_packet_gap_seconds < 0 or reconnect_seconds <= 0:
            raise ValueError("テレメトリ待ち時間設定が不正です")

        self.port = port
        self.baudrate = baudrate
        self.state_period = 1.0 / state_rate_hz
        self.sensor_period = 1.0 / sensor_rate_hz
        self.packet_gap = minimum_packet_gap_seconds
        self.reconnect_seconds = reconnect_seconds
        self.sea_level_pressure_hpa = sea_level_pressure_hpa
        self.allowed_remote_addresses = (
            frozenset(allowed_remote_addresses)
            if allowed_remote_addresses is not None
            else None
        )

        self._lock = threading.Lock()
        self._motion = MotionTelemetrySnapshot()
        self._sensor = SensorTelemetrySnapshot()
        self._twelite_error = "not initialized"
        self._last_event = ""
        self._event_queue: queue.Queue[str] = queue.Queue(maxsize=32)
        self._priority_queue: queue.Queue[str] = queue.Queue(maxsize=64)
        self._received_queue: queue.Queue[AppUartFrame] = queue.Queue(maxsize=64)
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._thread_main,
            name="auto-twelite-telemetry",
            daemon=True,
        )
        self._thread.start()

    def stop(self, timeout: float = 3.0) -> None:
        self._stop_event.set()
        thread = self._thread
        if thread is not None:
            try:
                thread.join(timeout=timeout)
            except RuntimeError:
                # Thread.start()自体が失敗した場合もAuto側へ例外を返さない。
                pass

    def update_motion(
        self,
        state: str,
        position_m: float,
        remaining_m: float,
        duty_percent: float,
        values: Any,
        event: str = "",
    ) -> None:
        """制御スレッドでは共有値とキューだけ更新し、UARTへ触れない。"""
        erpm = get_value(values, "erpm")
        motor_rpm = (
            erpm / MOTOR_POLE_PAIRS
            if isinstance(erpm, (int, float)) and MOTOR_POLE_PAIRS > 0
            else None
        )
        motor_temperature = get_value(values, "temp_motor_c")
        new_snapshot = MotionTelemetrySnapshot(
            state=_clean_token(state, 20),
            position_m=float(position_m),
            remaining_m=max(0.0, float(remaining_m)),
            duty_percent=float(duty_percent),
            motor_rpm=(
                float(motor_rpm)
                if isinstance(motor_rpm, (int, float))
                else None
            ),
            motor_temperature_c=(
                float(motor_temperature)
                if isinstance(motor_temperature, (int, float))
                else None
            ),
        )
        with self._lock:
            previous_state = self._motion.state
            self._motion = new_snapshot
            if event:
                new_event = event != self._last_event
                self._last_event = event
            else:
                new_event = False
                self._last_event = ""

        if previous_state != new_snapshot.state:
            self.publish_event(f"STATE,{previous_state}>{new_snapshot.state}")
        if event and new_event:
            self.publish_event(f"EVENT,{event}")

    def publish_event(self, event: str) -> None:
        """満杯時は古いイベントを1個捨て、呼出元を絶対に待たせない。"""
        try:
            self._event_queue.put_nowait(event)
            return
        except queue.Full:
            pass

    def publish_priority(self, message: str) -> None:
        """ACKなどの完成済みメッセージをイベントより先に送信する。"""

        if not message or len(message.encode("utf-8")) > 80:
            raise ValueError("優先メッセージはUTF-8で1～80 byteにしてください")
        if "\r" in message or "\n" in message:
            raise ValueError("優先メッセージに改行は使用できません")
        try:
            self._priority_queue.put_nowait(message)
            return
        except queue.Full:
            pass
        try:
            self._priority_queue.get_nowait()
        except queue.Empty:
            pass
        try:
            self._priority_queue.put_nowait(message)
        except queue.Full:
            pass

    def get_received(self, timeout: float = 0.0) -> AppUartFrame | None:
        """許可した送信元から届いた命令を制御ループ側で1個取得する。"""

        try:
            if timeout > 0:
                return self._received_queue.get(timeout=timeout)
            return self._received_queue.get_nowait()
        except queue.Empty:
            return None
        try:
            self._event_queue.get_nowait()
        except queue.Empty:
            pass
        try:
            self._event_queue.put_nowait(event)
        except queue.Full:
            pass

    def latest_sensor_snapshot(self) -> SensorTelemetrySnapshot:
        with self._lock:
            return self._sensor

    def current_state(self) -> str:
        with self._lock:
            return self._motion.state

    def twelite_error(self) -> str:
        with self._lock:
            return self._twelite_error

    def csv_sensor_values(self, now_monotonic: float) -> list[Any]:
        with self._lock:
            sensor = self._sensor
            state = self._motion.state
            twelite_error = self._twelite_error
        return sensor.csv_values(state, now_monotonic, twelite_error)

    def _set_sensor_snapshot(self, snapshot: SensorTelemetrySnapshot) -> None:
        with self._lock:
            old_error = self._sensor.error
            self._sensor = snapshot
        if snapshot.error and snapshot.error != old_error:
            print(
                f"[TELEMETRY WARN] センサ読取り失敗: {snapshot.error} "
                "（Auto制御は継続）",
                flush=True,
            )
        elif not snapshot.error and old_error:
            print("[TELEMETRY] I2Cセンサを認識しました", flush=True)

    def _set_twelite_error(self, error: str) -> None:
        with self._lock:
            previous = self._twelite_error
            self._twelite_error = error
        if error and error != previous:
            print(
                f"[TELEMETRY WARN] TWELITE送信不可: {error} "
                "（Auto制御は継続）",
                flush=True,
            )
        elif not error and previous:
            print("[TELEMETRY] TWELITE接続を確認しました", flush=True)

    def _motion_snapshot(self) -> MotionTelemetrySnapshot:
        with self._lock:
            return self._motion

    def _next_event(self) -> str | None:
        try:
            return self._event_queue.get_nowait()
        except queue.Empty:
            return None

    def _next_priority(self) -> str | None:
        try:
            return self._priority_queue.get_nowait()
        except queue.Empty:
            return None

    def _queue_received(self, frame: AppUartFrame) -> None:
        if self.allowed_remote_addresses is not None:
            if frame.source_address not in self.allowed_remote_addresses:
                return
        if not frame.payload.startswith("C,"):
            return
        try:
            self._received_queue.put_nowait(frame)
            return
        except queue.Full:
            pass
        try:
            self._received_queue.get_nowait()
        except queue.Empty:
            pass
        try:
            self._received_queue.put_nowait(frame)
        except queue.Full:
            pass

    def _thread_main(self) -> None:
        twelite: TweliteUart | None = None
        sensors: _SensorBundle | None = None
        periodic_messages: deque[str] = deque(maxlen=24)
        decoder = AppUartStreamDecoder()
        sequence = 0
        sensor_version = 0
        sent_sensor_version = -1
        next_state_time = time.monotonic()
        next_sensor_time = time.monotonic()
        next_transmit_time = time.monotonic()
        next_twelite_retry = 0.0
        next_sensor_retry = 0.0

        try:
            while not self._stop_event.is_set():
                now = time.monotonic()

                if twelite is None and now >= next_twelite_retry:
                    try:
                        twelite = TweliteUart(
                            port=self.port,
                            baudrate=self.baudrate,
                            timeout=0.05,
                            firmware=APP_UART,
                        )
                        decoder = AppUartStreamDecoder()
                        # 切断中にたまった古い定期値は捨て、最新値から再開する。
                        periodic_messages.clear()
                        next_state_time = now
                        next_transmit_time = now
                        self._set_twelite_error("")
                    except Exception as exc:
                        self._set_twelite_error(f"{type(exc).__name__}: {exc}")
                        next_twelite_retry = now + self.reconnect_seconds

                if sensors is None and now >= next_sensor_retry:
                    try:
                        sensors = _SensorBundle()
                    except Exception as exc:
                        self._set_sensor_snapshot(
                            SensorTelemetrySnapshot(
                                error=f"{type(exc).__name__}: {exc}"
                            )
                        )
                        next_sensor_retry = now + self.reconnect_seconds

                if sensors is not None and now >= next_sensor_time:
                    try:
                        snapshot = sensors.read(self.sea_level_pressure_hpa)
                        self._set_sensor_snapshot(snapshot)
                        sensor_version += 1
                    except Exception as exc:
                        sensors.close()
                        sensors = None
                        self._set_sensor_snapshot(
                            SensorTelemetrySnapshot(
                                error=f"{type(exc).__name__}: {exc}"
                            )
                        )
                        next_sensor_retry = now + self.reconnect_seconds
                    next_sensor_time = now + self.sensor_period

                if twelite is not None:
                    try:
                        received_data = twelite.read_waiting()
                        for frame in decoder.feed(received_data):
                            self._queue_received(frame)
                    except Exception as exc:
                        try:
                            twelite.close()
                        except Exception:
                            pass
                        twelite = None
                        periodic_messages.clear()
                        self._set_twelite_error(
                            f"{type(exc).__name__}: {exc}"
                        )
                        next_twelite_retry = now + self.reconnect_seconds

                if now >= next_state_time:
                    motion = self._motion_snapshot()
                    periodic_messages.append(
                        build_auto_status_message(sequence, motion)
                    )
                    sensor = self.latest_sensor_snapshot()
                    if (
                        sensor_version != sent_sensor_version
                        and sensor.imu is not None
                        and sensor.environment is not None
                        and len(sensor.batteries) >= 3
                    ):
                        periodic_messages.extend(
                            build_telemetry_messages(
                                sequence,
                                sensor.imu,
                                sensor.environment,
                                sensor.batteries,
                            )
                        )
                        sent_sensor_version = sensor_version
                    sequence = (sequence + 1) % 1_000_000
                    next_state_time = now + self.state_period

                if twelite is not None and now >= next_transmit_time:
                    priority = self._next_priority()
                    event = None if priority is not None else self._next_event()
                    message = priority
                    if message is None and event is not None:
                        message = build_auto_event_message(sequence, event)
                    if message is None and periodic_messages:
                        message = periodic_messages.popleft()
                    if message is not None:
                        try:
                            twelite.send(message)
                        except Exception as exc:
                            # 送れなかった状態変化は、再接続後に再試行する。
                            # キューは有限長なので制御側を待たせることはない。
                            if event is not None:
                                self.publish_event(event)
                            if priority is not None:
                                self.publish_priority(priority)
                            periodic_messages.clear()
                            try:
                                twelite.close()
                            except Exception:
                                pass
                            twelite = None
                            self._set_twelite_error(
                                f"{type(exc).__name__}: {exc}"
                            )
                            next_twelite_retry = now + self.reconnect_seconds
                        next_transmit_time = now + self.packet_gap

                self._stop_event.wait(0.01)
        except Exception as exc:
            # 想定外のワーカー例外もAuto制御スレッドへは伝播させない。
            self._set_twelite_error(
                f"telemetry worker stopped: {type(exc).__name__}: {exc}"
            )
        finally:
            if twelite is not None:
                try:
                    twelite.close()
                except Exception:
                    pass
            if sensors is not None:
                sensors.close()

