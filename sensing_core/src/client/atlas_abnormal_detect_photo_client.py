import argparse
import json
import sys
from typing import Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from sensing_msgs.action import PipelineTask


class PipelineActionClient(Node):
    def __init__(self, action_name: str, namespace: str = ''):
        super().__init__('atlas_abnormal_detect_photo_action_client', namespace=namespace)
        self._client = ActionClient(self, PipelineTask, action_name)

    def send_goal(self, args) -> Optional[PipelineTask.Result]:
        if not self._client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Action server not available')
            return None

        goal = PipelineTask.Goal(
            task_name='atlas_abnormal_detect_photo',
            input_image_path=args.input or '',
            use_latest=args.use_latest,
            output_dir=args.output_dir or '',
            device_id=args.device_id,
            model_path=args.model_path or '',
            extra_json=args.extra_json or '',
            task_id=args.task_id or '',
            minitask_id=args.minitask_id or ''
        )

        send_future = self._client.send_goal_async(goal, feedback_callback=self.feedback_cb)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error('Goal rejected')
            return None

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result()
        if result is None:
            self.get_logger().error('No result returned')
            return None
        return result.result

    def feedback_cb(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info(f'feedback: stage={feedback.stage}, progress={feedback.progress:.2f}')


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description='Atlas abnormal detect photo action client (sample)')
    parser.add_argument('--action-name', default='atlas_abnormal_detect_photo/run', help='Action server name')
    parser.add_argument('--namespace', default='', help='ROS namespace, e.g. /robot_1')
    parser.add_argument('--input', default='', help='Input image path')
    parser.add_argument('--use-latest', action='store_true', help='Use latest cached image')
    parser.add_argument('--output-dir', default='', help='Output directory')
    parser.add_argument('--device-id', type=int, default=0, help='Device ID')
    parser.add_argument('--model-path', default='', help='Model path')
    parser.add_argument('--extra-json', default='', help='Extra JSON params, e.g. {"conf":0.6,"iou":0.4}')
    parser.add_argument('--task-id', default='', help='Task ID')
    parser.add_argument('--minitask-id', default='', help='Mini task ID')
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)
    rclpy.init()
    node = PipelineActionClient(args.action_name, namespace=args.namespace)
    try:
        result = node.send_goal(args)
        if result is None:
            sys.exit(1)
        payload = {
            'success': result.success,
            'message': result.message,
            'result_path': result.result_path,
            'input_image_path': result.input_image_path,
            'result_json': result.result_json
        }
        print(json.dumps(payload, ensure_ascii=False, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
