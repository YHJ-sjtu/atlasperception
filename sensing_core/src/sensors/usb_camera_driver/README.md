# usb_camera_driver

A simple ROS 2 Python driver that reads from a USB camera (device index or path) and publishes:

- `sensor_msgs/Image` on a configurable topic (default `usb_camera/image`)
- `std_msgs/Bool` alive heartbeat on a configurable topic (default `usb_camera/alive`)

## Parameters
- `device` (string/int): Camera device index or path (default `/dev/my_camera`).
- `frame_rate` (double): Target FPS (default `10.0`).
- `width`, `height` (int): Capture resolution (default `640x360`).
- `frame_id` (string): Frame ID for Image header (default `usb_camera`).
- `topic_image` (string): Image topic (default `usb_camera/image`).
- `topic_alive` (string): Alive topic (default `usb_camera/alive`).
- `heartbeat_timeout` (double): Seconds without frames before marking dead (default `2.0`).
- `heartbeat_period` (double): Heartbeat check period (default `0.5`).

## Launch
```bash
ros2 launch usb_camera_driver usb_camera.launch.py \
  device:=/dev/my_camera \
  frame_rate:=10.0 \
  width:=640 height:=360 \
  frame_id:=usb_camera
```

## Notes
- Uses OpenCV (`cv2`) and `cv_bridge`; ensure dependencies are installed in the environment.
- On frame read failure, the node will try to reopen the camera and publish `alive=False` after timeout.
