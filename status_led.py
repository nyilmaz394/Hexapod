"""Non-blocking GPIO status LED shared by the hexapod programs."""


class StatusLED:
    """Drive an active-high LED without making GPIO optional programs fail."""

    def __init__(self, pin=27, blink_interval=0.5):
        self.pin = pin
        self.blink_interval = blink_interval
        self._led = None
        self._state = None
        try:
            from gpiozero import LED

            self._led = LED(pin)
        except (ImportError, OSError, RuntimeError) as error:
            print(f"Status LED disabled (GPIO{pin}): {error}")

    def solid(self):
        if self._state == "solid":
            return
        self._state = "solid"
        if self._led is not None:
            self._led.on()

    def blink(self):
        if self._state == "blink":
            return
        self._state = "blink"
        if self._led is not None:
            self._led.blink(
                on_time=self.blink_interval,
                off_time=self.blink_interval,
                background=True,
            )

    def off(self):
        if self._state == "off":
            return
        self._state = "off"
        if self._led is not None:
            self._led.off()

    def close(self):
        self.off()
        if self._led is not None:
            self._led.close()
            self._led = None
