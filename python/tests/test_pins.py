"""Pins, LEDs, buttons and PWM outputs."""
import pytest

from costar import WaitTimeout, ms

TICK = 33 / 32768 * 1e9  # of the firmware's, in ns: it toggles the LED every 50


def test_a_blinking_led(tooling):
    led = tooling().led("mcu.gpio0", 19)
    assert not led.level
    on_at = led.wait(True, timeout=ms(200))
    assert led.level and on_at == pytest.approx(50 * TICK, rel=0.02)
    led.expect_pulse(ms(50.35), on=False, tolerance=0.01)
    wave = led.expect_blinking(period=ms(100.7), duty=0.5, cycles=4, tolerance=0.01)
    assert len(wave.edges) == 8
    assert wave.frequency == pytest.approx(9.93, rel=0.01)
    assert wave.duty == pytest.approx(0.5, abs=0.01)


def test_blinking_that_is_wrong_says_how(tooling):
    led = tooling().led("mcu.gpio0", 19)
    with pytest.raises(AssertionError, match="pin 19 of mcu.gpio0 blinked with a period of 100.* not 200000000 ns"):
        led.expect_blinking(period=ms(200))
    with pytest.raises(AssertionError, match="was on for 50.0% of the cycle .* not 25.0%"):
        led.expect_blinking(duty=0.25)
    with pytest.raises(AssertionError, match="was off for 50.* ns .* not 10000000 ns"):
        led.expect_pulse(ms(10), on=False)
    with pytest.raises(AssertionError, match="and should not have changed"):
        led.expect_steady(ms(200))


def test_a_pin_that_nothing_changes(tooling):
    pin = tooling().pin("mcu.gpio0", 3)
    pin.expect_steady(ms(10), on=False)
    with pytest.raises(WaitTimeout, match="pin 3 of mcu.gpio0 did not turn on by"):
        pin.wait(True, timeout=ms(10))
    with pytest.raises(ValueError, match="no registers device 'nothing' .it has gpio0"):
        pin.session.pin("mcu.nothing", 1)


def test_an_active_low_led_is_on_when_the_pin_is_low(tooling):
    session = tooling()
    led = session.led("mcu.gpio0", 19, active_low=True)
    assert led.level
    led.wait(False)
    # The LED and the pin are the same pin, as another reader sees it.
    assert session.inspect().register("mcu.gpio0", 1) & 1 << 19


def test_a_button(tooling):
    session = tooling()
    button = session.pin("mcu.gpio0", 9)
    session.run_until(ms(5))
    for _ in range(2):
        button.pulse(ms(10))
        session.run_for(ms(20))
    assert session.read("mcu", "presses") == 2
    button.drive(True, at=session.now + ms(10))
    session.run_for(ms(5))
    assert session.read("mcu", "presses") == 2
    session.wait_until(lambda: session.read("mcu", "presses") == 3, timeout=ms(10))
    button.release()
    session.run_for(ms(5))
    assert not session.read("mcu", "was_pressed")


def test_the_buttons_of_a_port_in_one_register(costar_session):
    # A machine without firmware, as an image built for the host sees its pins.
    session = costar_session(text='[[machine]]\nname = "a"\ndevices = [{ name = "gpio", kind = "registers" }]\n')
    one, two = session.pin("a.gpio", 1), session.pin("a.gpio", 2, active_low=True)
    two.release()
    one.pulse(ms(4), at=ms(2))
    two.pulse(ms(2), at=ms(3))

    def inputs(time):
        session.run_until(time)
        return session.inspect().register("a.gpio", 0)

    assert [inputs(ms(t)) for t in (1, 2, 3, 4, 5, 6)] == [0b100, 0b110, 0b010, 0b010, 0b110, 0b100]


def test_pwm(tooling):
    session = tooling()
    pwm = session.pwm("mcu.pwm1", 1)
    pwm.wait_duty(0.75, timeout=ms(5))  # it is high from the compare value on
    assert pwm.duty == pytest.approx(0.75, abs=0.01)
    assert pwm.frequency == pytest.approx(14.4e6 / 1001, rel=0.01)
    with pytest.raises(WaitTimeout, match="did not get to a duty cycle of 90.0%"):
        pwm.wait_duty(0.9, timeout=ms(5))
