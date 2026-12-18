"""V3 main.py: hold B1 during reset for maintenance."""
import machine
import time


def lights_out():
    pin = machine.Pin("PE11", machine.Pin.OUT, value=0)
    machine.bitstream(pin, 0, (400, 850, 800, 450), bytes(240))


def boot():
    lights_out()
    key = machine.Pin(machine.Pin.board.SW, machine.Pin.IN)
    for _ in range(40):
        if key.value():
            print("V3 maintenance: B1 held; application skipped")
            return
        time.sleep_ms(25)
    try:
        print("V3 autostart")
        import desklight_v3
        desklight_v3.main()
    finally:
        # Also covers an import error or Ctrl+C. No automatic restart loop.
        lights_out()


if __name__ == "__main__":
    boot()
