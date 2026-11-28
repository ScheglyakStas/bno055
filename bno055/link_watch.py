"""Whether the IMU is still giving data, for the node's periodic read (no ROS here)."""


class LinkWatch:
    """
    Judge the periodic reads, one call per read: good(), or bad() for a read that gave no data.

    A read gives no data either because nothing answered (a transmission error: the chip hung,
    unpowered or unwired; 2026-11-28 it stopped mid-reply while the robot was driven and only a
    power cycle brought it back) or because the chip answered with no orientation (an all-zero
    quaternion: out of fusion, as a chip that reset by itself comes back, in CONFIG mode).
    Before, both were a warning per read forever, or nothing at all, and the node's first
    configuration was never redone.

    LOST_AFTER s without a good read is the link lost, said once. While lost, a chip that
    answers is reconfigured, at most every RECONFIGURE_EVERY s.
    """

    LOST_AFTER = 1.0
    RECONFIGURE_EVERY = 1.0

    def __init__(self, now):
        self.last_good = now
        self.lost = False
        self.last_reconfigure = None

    def good(self, now):
        """Record a good read; the seconds the link was lost, if it was, else None."""
        outage = now - self.last_good if self.lost else None
        self.last_good = now
        self.lost = False
        return outage

    def bad(self, now, answered):
        """
        Record a read that gave no data.

        Return (lost_now, reconfigure): lost_now the first read past LOST_AFTER without a good
        one, reconfigure while lost when the chip ``answered`` (no orientation in its reply).
        """
        if now - self.last_good < self.LOST_AFTER:
            return False, False

        lost_now = not self.lost
        self.lost = True
        reconfigure = answered and (
            self.last_reconfigure is None
            or now - self.last_reconfigure >= self.RECONFIGURE_EVERY)

        if reconfigure:
            self.last_reconfigure = now

        return lost_now, reconfigure
