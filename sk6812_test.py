import machine
import time

# SK6812 RGBW (GRBW, 4 bytes/LED) on PA7 via 3.3V-5V level shifter
PIN_NAME = 'PA7'
MAX_LEDS = 60
TIMING = (400, 850, 800, 450)  # Standard 800 kHz timing (ns)

pin = machine.Pin(PIN_NAME, machine.Pin.OUT, value=0)


def show(buf):
    machine.bitstream(pin, 0, TIMING, buf)


def clear(n=MAX_LEDS):
    show(bytearray(n * 4))


def set_all(r=0, g=0, b=0, w=0, count=MAX_LEDS, total=MAX_LEDS):
    buf = bytearray(total * 4)
    for i in range(min(count, total)):
        idx = i * 4
        buf[idx] = g
        buf[idx + 1] = r
        buf[idx + 2] = b
        buf[idx + 3] = w
    show(buf)


def test_led_count(max_n=MAX_LEDS, step=10, w=30, delay_s=1.2):
    """Gradually light LEDs in steps; every 10th LED is green as a visual ruler."""
    print('=== Stage 1: LED Count Ruler Test ===')
    for count in range(step, max_n + 1, step):
        buf = bytearray(max_n * 4)
        for i in range(count):
            idx = i * 4
            if (i + 1) % 10 == 0:
                buf[idx] = 40      # Green marker at 10, 20, 30...
            else:
                buf[idx + 3] = w   # Soft white
        show(buf)
        print('Lit LEDs:', count)
        time.sleep(delay_s)


def test_max_brightness(count=MAX_LEDS, levels=(20, 50, 80, 120, 160, 200, 230, 255), delay_s=2.0):
    """Ramp white channel (W) brightness step by step to find power/thermal limit."""
    print('=== Stage 2: Max Brightness Ramp (W channel) ===')
    for lv in levels:
        set_all(0, 0, 0, lv, count=count, total=count)
        print('Brightness W =', lv, '/ 255')
        time.sleep(delay_s)
    # Return to safe comfortable level
    set_all(0, 0, 0, 40, count=count, total=count)
    print('Done! Returned to safe W = 40')


if __name__ == '__main__':
    test_led_count()
    test_max_brightness()
