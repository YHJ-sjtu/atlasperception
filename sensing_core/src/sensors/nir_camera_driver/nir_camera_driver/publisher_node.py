import os
import struct
import subprocess
import time
from pathlib import Path
from typing import Optional, Tuple
import threading

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from std_msgs.msg import Float32MultiArray, Bool, MultiArrayDimension
from sensor_msgs.msg import Image, CompressedImage
from ament_index_python.packages import get_package_prefix
from sensing_data_manager.data_manager import DataManager


class NIRCameraNode(Node):
    def __init__(self):
        super().__init__('nir_camera_node')
        pkg_dir = Path(__file__).resolve().parent.parent
        default_binary = pkg_dir / 'nir_camera_capture'
        try:
            prefix = Path(get_package_prefix('nir_camera_driver'))
            candidate = prefix / 'lib' / 'nir_camera_driver' / 'nir_camera_capture'
            if candidate.exists():
                default_binary = candidate
        except Exception:
            # fallback to source tree build output
            pass
        self.declare_parameter('binary_path', str(default_binary))
        self.declare_parameter('capture_interval', 1.0)
        self.declare_parameter('frame_id', 'nir_camera')
        self.declare_parameter('topic_visible', 'thermal_camera/visible_image')
        self.declare_parameter('topic_thermal', 'thermal_camera/thermal_image')
        self.declare_parameter('topic_raw', 'thermal_camera/raw')
        self.declare_parameter('topic_alive', 'thermal_camera/alive')
        self.declare_parameter('publish_compressed', True)
        self.declare_parameter('compressed_suffix', 'compressed')
        self.declare_parameter('compressed_quality', 80)
        self.declare_parameter('log_interval', 5.0)
        self.declare_parameter('timing_enabled', False)
        self.declare_parameter('timing_interval', 5.0)
        self.declare_parameter('heartbeat_period', 1.0)
        self.declare_parameter('heartbeat_timeout', 10.0)
        # keep save_outputs param for compatibility, but the current binary streams data; no files are written
        self.declare_parameter('save_outputs', False)
        self.declare_parameter('data_root', str(Path.home() / '.ros' / 'sensing_data/nir_camera'))
        self.declare_parameter('session_prefix', 'nir')

        self.binary_path = self.get_parameter('binary_path').get_parameter_value().string_value
        self.interval = self.get_parameter('capture_interval').value
        self.frame_id = self.get_parameter('frame_id').value
        # save_outputs retained but unused since binary streams over stdout
        self.save_outputs = bool(self.get_parameter('save_outputs').value)
        data_root = Path(self.get_parameter('data_root').value)
        session_prefix = self.get_parameter('session_prefix').value
        self.data_mgr = DataManager(data_root, name='nir_camera', session_prefix=session_prefix)

        self.bridge = CvBridge()
        self.topic_visible = self.get_parameter('topic_visible').value
        self.topic_thermal = self.get_parameter('topic_thermal').value
        self.pub_visible = self.create_publisher(Image, self.topic_visible, qos_profile_sensor_data)
        self.pub_thermal = self.create_publisher(Image, self.topic_thermal, qos_profile_sensor_data)
        self.pub_raw = self.create_publisher(
            Float32MultiArray, self.get_parameter('topic_raw').value, qos_profile_sensor_data
        )
        self.pub_alive = self.create_publisher(
            Bool, self.get_parameter('topic_alive').value, qos_profile_sensor_data
        )
        self.publish_compressed = bool(self.get_parameter('publish_compressed').value)
        self.compressed_suffix = str(self.get_parameter('compressed_suffix').value).strip('/')
        self.compressed_quality = int(self.get_parameter('compressed_quality').value)
        self._log_interval = float(self.get_parameter('log_interval').value)
        self._last_log_time = time.time()
        self._timing_enabled = bool(self.get_parameter('timing_enabled').value)
        self._timing_interval = float(self.get_parameter('timing_interval').value)
        self._last_timing_log = time.time()
        self.pub_visible_compressed = None
        self.pub_thermal_compressed = None
        if self.publish_compressed:
            self.pub_visible_compressed = self.create_publisher(
                CompressedImage,
                f"{self.topic_visible.rstrip('/')}/{self.compressed_suffix}",
                qos_profile_sensor_data
            )
            self.pub_thermal_compressed = self.create_publisher(
                CompressedImage,
                f"{self.topic_thermal.rstrip('/')}/{self.compressed_suffix}",
                qos_profile_sensor_data
            )
        # start the capture binary once and run a background reader thread
        self._proc = None
        self._reader_thread = None
        self._latest_thermal = None
        self._latest_visible = None
        self._latest_raw = None
        self._proc_lock = threading.Lock()

        self.timer = self.create_timer(self.interval, self.capture_and_publish)
        self.get_logger().info(f'NIR/thermal capture node started using binary {self.binary_path}')
        self._start_capture_process()

        self._last_msg_time = self.get_clock().now()
        self._alive_state = False
        hb_period = float(self.get_parameter('heartbeat_period').value)
        self._timeout = float(self.get_parameter('heartbeat_timeout').value)
        self._hb_timer = self.create_timer(hb_period, self._heartbeat)

    def _run_binary(self) -> Optional[Tuple[np.ndarray, np.ndarray, np.ndarray]]:
        """Run capture binary and parse streamed stdout.

        Binary protocol (little-endian):
        magic[6] = 'NIRPKT'
        uint32 version
        uint32 jpeg_len
        uint32 vis_len
        uint32 raw_count (float32 count)
        uint32 width
        uint32 height
        <jpeg_len bytes> thermal jpeg
        <vis_len bytes> visible jpeg
        <raw_count * 4 bytes> float32 raw temps
        """
        # legacy single-run method is replaced by streaming reader; keep for compatibility
        return None

    def _start_capture_process(self):
        with self._proc_lock:
            if self._proc is not None and self._proc.poll() is None:
                return
            cmd = [self.binary_path]
            try:
                self._proc = subprocess.Popen(
                    cmd,
                    cwd=str(Path(self.binary_path).parent),
                    env=self.data_mgr.env_with_output(),
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    bufsize=0,
                )
            except Exception as exc:
                self.get_logger().error(f'Failed to start capture binary: {exc}')
                self._proc = None
                return
            # start background reader
            self._reader_thread = threading.Thread(target=self._stream_reader, daemon=True)
            self._reader_thread.start()

    def _restart_proc(self):
        try:
            with self._proc_lock:
                if self._proc:
                    try:
                        self._proc.kill()
                    except Exception:
                        pass
                    self._proc = None
        finally:
            time.sleep(0.2)
            self._start_capture_process()

    def _stream_reader(self):
        """Continuously read packets from capture binary stdout and update latest frames."""
        if self._proc is None or self._proc.stdout is None:
            return
        stdout = self._proc.stdout
        buf = b''
        header_len = 6 + 6 * 4
        while True:
            try:
                # read header first
                # ensure we have at least header_len bytes
                while len(buf) < header_len:
                    chunk = stdout.read(header_len - len(buf))
                    if not chunk:
                        raise RuntimeError('capture stdout closed')
                    buf += chunk

                # find magic
                magic_pos = buf.find(b'NIRPKT')
                if magic_pos == -1:
                    # discard some leading bytes to avoid infinite growth
                    buf = buf[-header_len:]
                    continue
                if len(buf) < magic_pos + header_len:
                    # read more
                    need = magic_pos + header_len - len(buf)
                    more = stdout.read(need)
                    if not more:
                        raise RuntimeError('capture stdout closed')
                    buf += more

                header_bytes = buf[magic_pos: magic_pos + header_len]
                magic, version, jpeg_len, vis_len, raw_count, width, height = struct.unpack('<6sIIIIII', header_bytes)
                total_len = int(jpeg_len) + int(vis_len) + int(raw_count) * 4

                # ensure payload present
                start = magic_pos + header_len
                while len(buf) - start < total_len:
                    more = stdout.read(total_len - (len(buf) - start))
                    if not more:
                        raise RuntimeError('capture stdout closed while reading payload')
                    buf += more

                payload = buf[start:start + total_len]
                # advance buffer
                buf = buf[start + total_len:]

                # parse payload
                offset = 0
                jpeg_bytes = payload[offset:offset + jpeg_len]
                offset += jpeg_len
                vis_bytes = payload[offset:offset + vis_len]
                offset += vis_len
                raw_bytes = payload[offset:offset + raw_count * 4]

                thermal = cv2.imdecode(np.frombuffer(jpeg_bytes, np.uint8), cv2.IMREAD_COLOR) if jpeg_len > 0 else None
                visible = cv2.imdecode(np.frombuffer(vis_bytes, np.uint8), cv2.IMREAD_COLOR) if vis_len > 0 else None
                raw = np.frombuffer(raw_bytes, dtype=np.float32).reshape((-1,)) if raw_count > 0 else None
                if raw is not None and width and height and raw.size >= width * height:
                    raw = raw[: width * height].reshape((height, width))

                # update latest frames
                with self._proc_lock:
                    self._latest_thermal = thermal
                    self._latest_visible = visible
                    self._latest_raw = raw
                    self._last_msg_time = self.get_clock().now()

            except Exception as exc:
                self.get_logger().error(f'Capture stream reader error: {exc}')
                # attempt restart
                self._restart_proc()
                break

    def _log_proc_failure(self, proc: subprocess.Popen, reason: str):
        stderr_data = proc.stderr.read() if proc.stderr else b''
        proc.kill()
        self.get_logger().error(f'Capture binary failed: {reason}, stderr={stderr_data.decode(errors="ignore")}')

    def capture_and_publish(self):
        start = time.time()
        t0 = start
        # publish latest cached frames produced by background reader
        with self._proc_lock:
            thermal_img = None if self._latest_thermal is None else self._latest_thermal.copy()
            visible_img = None if self._latest_visible is None else self._latest_visible.copy()
            raw_data = None if self._latest_raw is None else self._latest_raw.copy()
        if thermal_img is None or visible_img is None:
            self.get_logger().warning('No frames available from capture stream')
            return

        stamp = self.get_clock().now().to_msg()
        t_after_copy = time.time()

        visible_subs = self.pub_visible.get_subscription_count()
        thermal_subs = self.pub_thermal.get_subscription_count()
        raw_subs = self.pub_raw.get_subscription_count()
        vis_comp_subs = self.pub_visible_compressed.get_subscription_count() if self.pub_visible_compressed else 0
        ir_comp_subs = self.pub_thermal_compressed.get_subscription_count() if self.pub_thermal_compressed else 0

        if visible_subs > 0:
            t_vis_start = time.time()
            vis_msg = self.bridge.cv2_to_imgmsg(visible_img, encoding='bgr8')
            t_vis_conv_end = time.time()
            vis_msg.header.stamp = stamp
            vis_msg.header.frame_id = self.frame_id
            self.pub_visible.publish(vis_msg)
            t_vis_pub_end = time.time()
        else:
            t_vis_start = t_vis_conv_end = t_vis_pub_end = time.time()

        if self.publish_compressed and self.pub_visible_compressed and vis_comp_subs > 0:
            t_vis_comp_start = time.time()
            vis_comp = self._encode_compressed(visible_img, stamp, self.compressed_quality)
            if vis_comp is not None:
                self.pub_visible_compressed.publish(vis_comp)
            t_vis_comp_end = time.time()
        else:
            t_vis_comp_start = t_vis_comp_end = time.time()

        if thermal_subs > 0:
            t_ir_start = time.time()
            ir_msg = self.bridge.cv2_to_imgmsg(thermal_img, encoding='bgr8')
            t_ir_conv_end = time.time()
            ir_msg.header.stamp = stamp
            ir_msg.header.frame_id = self.frame_id
            self.pub_thermal.publish(ir_msg)
            t_ir_pub_end = time.time()
        else:
            t_ir_start = t_ir_conv_end = t_ir_pub_end = time.time()

        if self.publish_compressed and self.pub_thermal_compressed and ir_comp_subs > 0:
            t_ir_comp_start = time.time()
            ir_comp = self._encode_compressed(thermal_img, stamp, self.compressed_quality)
            if ir_comp is not None:
                self.pub_thermal_compressed.publish(ir_comp)
            t_ir_comp_end = time.time()
        else:
            t_ir_comp_start = t_ir_comp_end = time.time()

        if raw_data is not None and raw_subs > 0:
            t_raw_start = time.time()
            raw_msg = Float32MultiArray()
            raw_msg.data = raw_data.astype(np.float32).flatten().tolist()
            h, w = raw_data.shape
            raw_msg.layout.dim = [
                MultiArrayDimension(label='height', size=h, stride=h * w),
                MultiArrayDimension(label='width', size=w, stride=w),
            ]
            self.pub_raw.publish(raw_msg)
            t_raw_end = time.time()
        else:
            t_raw_start = t_raw_end = time.time()

        self.pub_alive.publish(Bool(data=True))
        self._last_msg_time = self.get_clock().now()
        duration = time.time() - start
        now = time.time()
        if now - self._last_log_time >= self._log_interval:
            self._last_log_time = now
            self.get_logger().info(f'Published thermal/visible frame in {duration:.2f}s')

        if self._timing_enabled and (now - self._last_timing_log >= self._timing_interval):
            self._last_timing_log = now
            self.get_logger().info(
                'Timing(s): copy={:.4f} vis_conv={:.4f} vis_pub={:.4f} vis_comp={:.4f} '
                'ir_conv={:.4f} ir_pub={:.4f} ir_comp={:.4f} raw={:.4f} total={:.4f} '
                'subs(vis={},vis_c={},ir={},ir_c={},raw={})'.format(
                    (t_after_copy - t0),
                    (t_vis_conv_end - t_vis_start),
                    (t_vis_pub_end - t_vis_conv_end),
                    (t_vis_comp_end - t_vis_comp_start),
                    (t_ir_conv_end - t_ir_start),
                    (t_ir_pub_end - t_ir_conv_end),
                    (t_ir_comp_end - t_ir_comp_start),
                    (t_raw_end - t_raw_start),
                    duration,
                    visible_subs,
                    vis_comp_subs,
                    thermal_subs,
                    ir_comp_subs,
                    raw_subs,
                )
            )

    def _heartbeat(self):
        now = self.get_clock().now()
        elapsed = (now - self._last_msg_time).nanoseconds / 1e9
        alive = elapsed <= self._timeout
        if alive != self._alive_state:
            self._alive_state = alive
            self.pub_alive.publish(Bool(data=alive))

    @staticmethod
    def _encode_compressed(img: np.ndarray, stamp, quality: int) -> Optional[CompressedImage]:
        if img is None:
            return None
        enc_params = [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)]
        ok, encoded = cv2.imencode('.jpg', img, enc_params)
        if not ok:
            return None
        msg = CompressedImage()
        msg.header.stamp = stamp
        msg.format = 'jpeg'
        msg.data = encoded.tobytes()
        return msg


def main():
    rclpy.init()
    node = NIRCameraNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
