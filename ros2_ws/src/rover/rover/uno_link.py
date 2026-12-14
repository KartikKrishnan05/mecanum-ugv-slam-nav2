"""USB link to the Arduino UNO motor controller (firmware/uno_motor_controller)."""

import time

import serial

ENCODER_SILENT = 0x0F  # one bit per motor
SHIELD_FAULT = 0x10


def frame(text):
    """Add the checksum and line ending."""
    checksum = 0
    for byte in text.encode():
        checksum ^= byte
    return f"{text}*{checksum:02X}\n".encode()


def parse(line):
    """
    Return (counts, status, uno_ms) from a report line, or None if it is not valid.

    uno_ms is the UNO's clock when it read the counts, or None from older firmware.
    """
    text, star, _ = line.decode(errors="ignore").partition("*")
    if not star or frame(text).strip() != line.strip():
        return None
    fields = text.split()
    if len(fields) not in (6, 7) or fields[0] != "E":
        return None
    try:
        values = [int(field) for field in fields[1:]]
    except ValueError:
        return None
    return values[:4], values[4], values[5] if len(values) == 6 else None


class UnoLink:
    """Sends motor speeds to the UNO, reconnecting when the cable is replugged."""

    def __init__(self, port, logger, on_report=None):
        """
        :param on_report: called as on_report(counts, status, session, stamp) for
            every encoder report. counts are the UNO's running totals for M1-M4;
            session changes whenever the UNO restarts them from zero (reconnect);
            stamp is when the counts were read, in seconds: on the UNO's clock if
            its firmware sends it (exact intervals), else time.monotonic() at arrival.
        """
        self.port = port
        self.log = logger
        self.on_report = on_report
        self.serial = None
        self.buffer = b""
        self.last_report = None
        self.next_try = 0.0
        self.opened = 0.0
        self.ready = False
        self.session = 0

    def poll(self):
        """Read pending encoder reports without sending a command."""
        try:
            if self.connect():
                self.receive()
        except (serial.SerialException, OSError) as error:
            self.log.error(f"Lost the UNO: {error}")
            self.close()

    def send(self, speeds):
        """Send M1-M4 speeds (-1..1). Call often: the UNO stops after 0.3 s of silence."""
        try:
            if not self.connect():
                return
            self.receive()
            if self.ready:
                values = " ".join(str(round(s * 1000)) for s in speeds)
                self.serial.write(frame(f"V {values}"))
        except (serial.SerialException, OSError) as error:
            self.log.error(f"Lost the UNO: {error}")
            self.close()

    def connect(self):
        """Open the port if needed, at most once a second."""
        if self.serial:
            return True
        now = time.monotonic()
        if now < self.next_try:
            return False
        self.next_try = now + 1.0
        try:
            self.serial = serial.Serial(
                self.port, 115200, timeout=0, write_timeout=0.1, exclusive=True
            )
        except (serial.SerialException, OSError) as error:
            self.log.error(
                f"Cannot open the UNO at {self.port}: {error}",
                throttle_duration_sec=5.0,
            )
            return False
        self.buffer = b""
        self.last_report = None
        self.opened = now  # opening the port restarts the UNO: wait for a report
        self.session += 1  # ... and its encoder counts start again from zero
        return True

    def receive(self):
        """Read reports, and tell the user about problems."""
        self.buffer += self.serial.read(4096)
        *lines, self.buffer = self.buffer.split(b"\n")
        self.buffer = self.buffer[-200:]
        now = time.monotonic()
        for line in lines:
            report = parse(line)
            if report is None:
                continue
            self.last_report = now
            self.warn(report[1])
            if self.on_report:
                stamp = now if report[2] is None else report[2] / 1000.0
                self.on_report(report[0], report[1], self.session, stamp)

        was_ready = self.ready
        self.ready = self.last_report is not None and now - self.last_report < 1.0
        if self.ready and not was_ready:
            self.log.info(f"UNO connected at {self.port}")
        elif not self.ready and now - (self.last_report or self.opened) > 4.0:
            self.log.error(
                "The UNO is not answering. Has firmware/flash.sh been run?",
                throttle_duration_sec=5.0,
            )

    def warn(self, status):
        """Report the problems flagged by the UNO."""
        if status & SHIELD_FAULT:
            self.log.error(
                "The UNO cannot reach the motor shield", throttle_duration_sec=5.0
            )
        if status & ENCODER_SILENT:
            motors = [f"M{i + 1}" for i in range(4) if status & (1 << i)]
            self.log.warn(
                f"No encoder signal from {', '.join(motors)}: "
                "wheel blocked, battery off, or encoder unplugged",
                throttle_duration_sec=5.0,
            )

    def close(self):
        """Close the port."""
        self.ready = False
        if self.serial:
            try:
                self.serial.close()
            except (serial.SerialException, OSError):
                pass
        self.serial = None
        self.next_try = time.monotonic() + 1.0
