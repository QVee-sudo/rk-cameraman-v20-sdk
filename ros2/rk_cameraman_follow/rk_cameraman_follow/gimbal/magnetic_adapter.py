"""Search input adapter. Synthetic magnetic north is explicitly opt-in."""
import math

from .magnetic_recovery import Compass, MagneticRecovery


STYLES = ("nom", "mp30", "mn30", "hp30", "hn30", "sp20", "sn20", "rp30", "both30")


class MagneticInput:
    """One estimator per uninterrupted episode. Preserve original EN endpoints."""

    def __init__(self, style, *, simulated_robot=False):
        if style not in STYLES:
            raise ValueError("Unknown magnetic input condition")
        self.bias = math.radians(30.) if style in ("rp30", "both30") else 0.
        self.compass = Compass(forward=(1, 0, 0)) if simulated_robot is True else None
        self.core = MagneticRecovery()
        self.latest = None

    def robot(self, stamp, odom):
        t = odom.header.stamp
        if t.sec * 1_000_000_000 + t.nanosec != stamp:
            raise ValueError("Mixed odometry timestamps")
        # The bridge publishes odom -> base_footprint as pure yaw and a body yaw rate.
        q = odom.pose.pose.orientation
        rate = float(odom.twist.twist.angular.z)
        if not (math.isfinite(rate) and math.isclose(math.hypot(q.w, q.z), 1., abs_tol=1e-5)):
            raise ValueError("Invalid planar odometry")
        yaw = math.atan2(2*q.w*q.z, 1-2*q.z*q.z)
        if self.compass is None:
            # There is no hardware magnetic measurement in the current odometry API.
            # Mark north unavailable so the estimator uses only its RGB fallback.
            reason = "robot_magnetometer_unavailable"
            self.core.robot(stamp, yaw, None, reason=reason)
            return dict(stampNs=stamp, source="unavailable", odomYawRad=yaw, biasRad=None,
                        magneticUT=None, gyroRadS=None, headingRad=None,
                        northYawRad=None, headingErrorRad=None, reason=reason)

        # Explicit simulation only. Never label this odometry-derived field as hardware.
        # Clockwise heading = pi/2 - yaw + bias. Rotate the world field into FLU.
        h = math.pi/2 - yaw + self.bias
        field = (22.*math.cos(h), 22.*math.sin(h), -43.)
        gyro = (0., 0., rate)
        heading = self.compass.update(stamp, (0., 0., 1.), field, gyro, calibrated=True)
        self.core.robot(stamp, yaw, heading, reason=self.compass.reason)
        north = error = None
        if heading is not None:
            north = (yaw+heading+math.pi) % math.tau - math.pi
            error = math.remainder(heading-h, math.tau)
        return dict(stampNs=stamp, source="ideal_odom", odomYawRad=yaw, biasRad=self.bias,
                    magneticUT=field, gyroRadS=gyro, headingRad=heading,
                    northYawRad=north, headingErrorRad=error, reason=self.compass.reason)

    def anchor(self, stamp, x, y, vx, vy):
        self.core.anchor(stamp, x, y, vx, vy)
        return True

    def observe(self, packet, *, expired=False):
        valid = packet["valid"] and not expired
        sample = dict(stampNs=packet["stampNs"], epoch=packet["epoch"], valid=valid,
                      eastM=packet["xM"] if valid else 0., northM=packet["yM"] if valid else 0.,
                      lateStep=packet["lateStep"] if valid else None,
                      reason="expired_packet" if expired else ("ok" if valid else "invalid_segment"))
        self.core.phone(sample, packet["arrivalNs"])
        self.latest = packet if valid else None
        return valid

    def estimate(self, stamp, xyz, optical_yaw):
        out = self.core.estimate(stamp, xyz, optical_yaw)
        used = out["source"] == "magnetic"
        latest = self.latest
        seq = (latest["seq"] if used and latest and latest["stampNs"] == out["packetNs"]
               and latest["arrivalNs"] == out["arrivalNs"] else None)
        out.update(usedPhone=used, lastSeq=seq, fallback=out["source"] == "visual")
        return out
