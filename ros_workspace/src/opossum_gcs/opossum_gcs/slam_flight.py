"""What the child's slam_node and the parent's parent_slam do the same way around a flight:
the state topic, the debug log's events, and saving the mosaic and the log when a flight ends
or the node stops. Both nodes inherit it (class SlamNode(SlamFlight, Node)).

It uses what both nodes set up in __init__: get_logger(), flight (None between flights),
flight_log, writer (slam_files.MosaicWriter), mosaic, slam, path, here, last_state,
mosaic_min_height, state_pub and saved_pub, and their meta(flight, why).
"""

import time

from std_msgs.msg import String


class SlamFlight:

    def event(self, kind, **fields):
        log = self.flight_log
        if log is not None:
            log.event(kind, **fields)

    def _log(self, level, text):
        getattr(self.get_logger(), level)(text)
        self.event('log', level=level, text=text)

    def set_state(self, state):
        if state != self.last_state:
            self.state_pub.publish(String(data=state))
            self.get_logger().info(f'SLAM {state}')
            self.event('slam_state', state=state)
            self.last_state = state

    def trail(self):
        return [(ps.pose.position.x, ps.pose.position.y) for ps in self.path.poses]

    def end_flight(self, why):
        flight, self.flight = self.flight, None
        if flight is None:
            return
        duration = time.monotonic() - flight['start_mono']
        if self.mosaic is None or not self.mosaic.frames:
            self.get_logger().warn(f'Flight over ({why}, {duration:.0f} s): nothing mapped, no mosaic saved. '
                                   f'SLAM never tracked above mosaic_min_height ({self.mosaic_min_height} m)')
        else:
            self.writer.wait()                   # an autosave may still be writing
            self.writer.save(flight['base'], self.mosaic, self.trail(), self.here, self.meta(flight, why))
            self.saved_pub.publish(String(data=flight['base'] + '.png'))
            self.get_logger().info(f'Flight over ({why}, {duration:.0f} s): saving {flight["base"]}.png')
        self.close_log(why, duration)
        self.slam = self.mosaic = None
        self.set_state('idle')

    def close_log(self, why, duration):
        log, self.flight_log = self.flight_log, None
        if log is None:
            return
        log.event('flight_end', why=why, seconds=round(duration, 1),
                  mosaic_frames=self.mosaic.frames if self.mosaic is not None else 0,
                  restarts=self.slam.resets if self.slam is not None else 0)
        if self.slam is not None and len(self.slam.pts):
            log.save_map(points=self.slam.pts, descriptors=self.slam.desc, keyframe=self.slam.kf_of,
                         seen=self.slam.seen, found=self.slam.found)
        log.close()
        self.get_logger().info(f'Debug log closed: {log.frames} frames, {log.images_written} images '
                               f'({log.bytes / 1e6:.0f} MB), {log.images_dropped} dropped')

    def finish(self):
        """Shutting down: save a flight in progress and its log, and let any write finish."""
        if self.flight is not None and self.mosaic is not None and self.mosaic.frames:
            self.writer.wait()
            self.writer.save(self.flight['base'], self.mosaic, self.trail(), self.here,
                             self.meta(self.flight, 'node stopped mid-flight'), background=False)
        if self.flight is not None:
            self.close_log('node stopped mid-flight', time.monotonic() - self.flight['start_mono'])
        self.writer.wait()
