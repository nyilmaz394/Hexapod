"""Disable every servo PWM output on both PCA9685 controllers."""

from adafruit_servokit import ServoKit


PCA9685_ADDRESSES = (0x40, 0x41)


def main():
    failures = []
    for address in PCA9685_ADDRESSES:
        try:
            kit = ServoKit(channels=16, address=address)
        except Exception as error:
            failures.append(f"0x{address:02X}: initialization failed: {error}")
            continue

        for channel in range(16):
            try:
                kit.servo[channel].angle = None
            except Exception as error:
                failures.append(f"0x{address:02X} channel {channel}: {error}")

    if failures:
        print("Some PWM outputs could not be disabled:")
        for failure in failures:
            print(f"  {failure}")
        return 1

    print("All PCA9685 servo PWM outputs are disabled.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
