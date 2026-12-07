"""Shared ROS execution context and base client."""
import time
import signal
import threading
from contextlib import contextmanager

import rclpy

from .node import MotionNode


@contextmanager
def motion_context():
    """Keep ROS alive for cancellation when the operator interrupts."""
    owns = not rclpy.ok()
    previous = {}
    if owns:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        if threading.current_thread() is threading.main_thread():
            def interrupted(signum, frame):
                raise KeyboardInterrupt(f'Signal {signum}')
            for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                previous[signum] = signal.getsignal(signum)
                signal.signal(signum, interrupted)
    try:
        yield
    finally:
        if owns:
            for signum, handler in previous.items():
                signal.signal(signum, handler)
            if rclpy.ok():
                rclpy.shutdown()


class MotionClient(MotionNode):
    def spin_once(self, timeout_sec=.01):
        if self.executor is not self.event_executor:
            self.event_executor.add_node(self)
        self.event_executor.spin_once(timeout_sec=timeout_sec)

    def destroy_node(self):
        self.event_executor.remove_node(self)
        self.event_executor.shutdown(timeout_sec=1.)
        return super().destroy_node()

    def wait(self, predicate, timeout=5., health=False):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() > deadline:
                raise TimeoutError('ROS response timed out')
            self.spin_once(timeout_sec=.01)
            if health:
                self.health()

    def service(self, kind, name, request):
        client = self.create_client(kind, name)
        try:
            if not client.wait_for_service(timeout_sec=3.):
                raise RuntimeError('Service unavailable: ' + name)
            future = client.call_async(request)
            self.wait(future.done, 5.)
            return future.result()
        finally:
            self.destroy_client(client)

