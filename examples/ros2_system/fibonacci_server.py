#!/usr/bin/env python3
"""Cancellable ROS2 action server for the action monitoring tutorial."""

import time

import rclpy
from example_interfaces.action import Fibonacci
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor


def accept(request):
    print(f"Received order {request.order}", flush=True)
    return GoalResponse.ACCEPT if request.order >= 2 else GoalResponse.REJECT


def execute(handle):
    sequence = [0, 1]
    while len(sequence) < handle.request.order:
        time.sleep(0.15)
        if handle.is_cancel_requested:
            handle.canceled()
            return Fibonacci.Result(sequence=sequence)
        # Fibonacci uses int32[] and the 48th term overflows.
        if len(sequence) >= 47:
            handle.abort()
            return Fibonacci.Result(sequence=sequence)
        sequence.append(sequence[-1] + sequence[-2])
        handle.publish_feedback(Fibonacci.Feedback(sequence=sequence))
    handle.succeed()
    return Fibonacci.Result(sequence=sequence)


def main():
    rclpy.init()
    node = rclpy.create_node("fibonacci_server")
    server = ActionServer(
        node, Fibonacci, "/fibonacci", execute,
        callback_group=ReentrantCallbackGroup(),
        goal_callback=accept, cancel_callback=lambda handle: CancelResponse.ACCEPT,
    )
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        server.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
