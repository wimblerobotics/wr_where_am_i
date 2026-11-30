#!/usr/bin/env python3
# Copyright 2026 Wimble Robotics
# SPDX-License-Identifier: Apache-2.0
"""Answer where_am_i's "which place am I in?" questions from a terminal.

A minimal operator interface; a phone app, web page or chat bot works the
same way: show the two places from /where_am_i/question, then call
/where_am_i/pick_best (place 1) or /where_am_i/pick_rival (place 2).

Run it next to the robot's ROS graph:

    python3 answer_questions.py
"""

import json
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


class QuestionAnswerer(Node):
    """Print open questions; send the operator's choice back."""

    def __init__(self) -> None:
        """Subscribe to questions and create the pick clients."""
        super().__init__('where_am_i_answerer')
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/where_am_i/question', self._on_question, latched)
        self.pick = {'1': self.create_client(Trigger, '/where_am_i/pick_best'),
                     '2': self.create_client(Trigger, '/where_am_i/pick_rival')}
        self.open = False

    def _on_question(self, msg: String) -> None:
        question = json.loads(msg.data)
        self.open = bool(question.get('open'))
        if self.open:
            print(f"\n{question['text']}\nType 1 or 2 and Enter: ", end='', flush=True)
        else:
            print('\n(question closed)')

    def answer(self, choice: str) -> None:
        """Send the choice; the reply is where_am_i's new status."""
        client = self.pick.get(choice)
        if client is None or not self.open:
            print('No open question, or not 1/2.')
            return
        future = client.call_async(Trigger.Request())
        future.add_done_callback(lambda done: print(f'-> {done.result().message}'))


def main() -> None:
    """Spin in a thread; read answers from stdin."""
    rclpy.init()
    node = QuestionAnswerer()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    try:
        while rclpy.ok():
            node.answer(input().strip())
    except (KeyboardInterrupt, EOFError, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
