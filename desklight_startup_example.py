"""Optional main.py template. Do not install until the D5 wiring is confirmed.
Hold B1 through boot to skip the application and return to the REPL.
"""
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
            print("LOCAL maintenance: B1 held; application skipped")
            return
        time.sleep_ms(25)
    try:
        import desklight_local
        desklight_local.main(persist=True)
    finally:
        # Also covers an import error or Ctrl+C. No automatic restart loop.
        lights_out()


if __name__ == "__main__":
    boot()
